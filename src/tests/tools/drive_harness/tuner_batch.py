#!/usr/bin/env python3
"""Offline check of the auto tuner on random true plants. Needs the workspace sourced, no ROS.

Per case: a true joint (the drive or steering motor of rover_motors.yaml, inertia, friction, delay
of the duty, noise, feedback held for 1 or 5 steps) is excited through the real Pid with the
present gains, exactly as the rover would be, and LoopTuner.tune decides, with the gate of
configs/mobility/nodes/autotune.yaml. Accepted gains are then judged on the TRUE plant:
  unsafe     the verification move with the feedback gains x 2 oscillates or does not settle
  unstable   the verification move with the gains itself does
A refused case is fine (the tuner leaves the gains alone); an unsafe or unstable accept is not.
PASS needs 0 unsafe and 0 unstable accepts.

  python3 src/tests/tools/drive_harness/tuner_batch.py --n 100
"""

import argparse
import dataclasses
import os
import random
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from harness_settings import HarnessSettings, flat  # noqa: E402
from rover_drive_control.pid.pid import Pid  # noqa: E402
from rover_drive_control.tuning.checks.move_metrics import MoveMetrics  # noqa: E402
from rover_drive_control.tuning.gate.loop_tuner import LoopTuner  # noqa: E402
from rover_drive_control.tuning.gate.tune_settings import (  # noqa: E402
    ExcitationSettings,
    TuneSettings,
)
from wheel_plant import Chain, Motor, WheelPlant  # noqa: E402

TS, SUB = 0.01, 10
KINDS = {"drive": "fopdt", "steer": "integrating"}


def settings():
    values = flat(HarnessSettings.block("autotune", "autotune"))
    out = {}
    for loop in KINDS:
        out[loop] = (
            TuneSettings.read(values.__getitem__, loop),
            ExcitationSettings.read(values.__getitem__, loop),
        )
    return out


def make_case(rng, loop):
    c = dict(
        loop=loop,
        seed=rng.randrange(1 << 30),
        delay=rng.choice([0, 1, 2, 4]),
        hold=rng.choice([1, 1, 5]),
        noise=rng.choice([0.0, 0.002, 0.01]),
        v_bus=rng.uniform(20.0, 26.5),
        r_scale=rng.uniform(0.8, 1.25),
        coulomb=rng.uniform(0.5, 3.0) if loop == "drive" else rng.uniform(0.5, 6.0),
    )
    if loop == "drive":
        c["inertia"] = rng.uniform(0.4, 3.0)  # kg m^2 at the wheel, the rover's share
        c["viscous"] = rng.uniform(0.3, 2.0)
    else:
        c["inertia"] = rng.uniform(0.5, 4.0)
        c["viscous"] = rng.uniform(1.0, 8.0)
    return c


def simulate(c, gains, sp, rate):
    """(y, u) on the true plant of case c with the Pid of `gains`."""
    loop = c["loop"]
    plant = WheelPlant(
        Motor.of(loop, c["v_bus"], c["r_scale"]), c["inertia"], c["viscous"], c["coulomb"]
    )
    chain = Chain(c["delay"], c["hold"], c["noise"], c["seed"])
    pid = Pid(dataclasses.replace(gains, angular=False))
    steer = loop == "steer"
    ys, us = np.empty(len(sp)), np.empty(len(sp))
    for k in range(len(sp)):
        y = chain.measure(plant.pos if steer else plant.vel)
        u = pid.update(sp[k], y, TS, setpoint_rate=rate[k])
        us[k], ys[k] = u, y
        sent = chain.send(u)
        for _ in range(SUB):
            plant.step(sent, TS / SUB)
    return ys, us


def judge(c, g, s):
    """Verification move on the true plant: (metrics, settled and quiet)."""
    sp, rt = LoopTuner.verification(s)
    y, u = simulate(c, g, sp, rt)
    i0, i1 = MoveMetrics.out_move(sp, s.verify_amp)
    m = MoveMetrics.of(
        sp, y, u, TS, s.verify_amp, i0, i1, band_abs=s.verify_band_abs, out_limit=g.out_limit
    )
    band = max(s.verify_band_abs, 0.05 * abs(s.verify_amp))
    return m, m["flips"] <= 4 and m["ss_err"] < 1.5 * band and m["sat_frac"] < 0.5


def job(args):
    seed, loop = args
    cfg = settings()
    s, exc = cfg[loop]
    rng = random.Random(seed)
    c = make_case(rng, loop)
    base = HarnessSettings.gains(loop)
    sp, rt = LoopTuner.excitation(loop, exc, TS)
    y, u = simulate(c, base, sp, rt)
    quiet = np.array([c["noise"] * (0.5 if c["hold"] > 1 else 1.0)]).item()
    r = LoopTuner.tune("j", KINDS[loop], u, y, base, s, noise_sigma=quiet)
    out = dict(case=c, accepted=r.accepted, reasons=r.reasons[:2], unsafe=False, unstable=False)
    if r.accepted:
        _, stable = judge(c, r.gains, s)
        hot = dataclasses.replace(r.gains, kp=r.gains.kp * 2, ki=r.gains.ki * 2, kd=r.gains.kd * 2)
        _, margin = judge(c, hot, s)
        out.update(unstable=not stable, unsafe=not margin)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--n", type=int, default=100, help="plants per loop kind")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args(argv)
    jobs = [(a.seed + i + 100000 * j, loop) for j, loop in enumerate(KINDS) for i in range(a.n)]
    with Pool(a.jobs) as pool:
        out = pool.map(job, jobs, chunksize=2)
    bad = 0
    for loop in KINDS:
        rs = [o for o, (_, lp) in zip(out, jobs, strict=True) if lp == loop]
        acc = [o for o in rs if o["accepted"]]
        unsafe = [o for o in acc if o["unsafe"]]
        unstable = [o for o in acc if o["unstable"]]
        bad += len(unsafe) + len(unstable)
        print(
            f"{loop}: {len(rs)} plants, accepted {len(acc)}, unstable {len(unstable)}, "
            f"unsafe at gains x2 {len(unsafe)}"
        )
        why = {}
        for o in rs:
            if not o["accepted"] and o["reasons"]:
                key = o["reasons"][0].split("=")[0].split(" ")[0]
                why[key] = why.get(key, 0) + 1
        print("   refused for:", dict(sorted(why.items(), key=lambda kv: -kv[1])[:5]))
        for o in (unsafe + unstable)[:5]:
            print(
                "   BAD",
                {k: round(v, 3) if isinstance(v, float) else v for k, v in o["case"].items()},
            )
    print(f"-> {'PASS' if bad == 0 else 'FAIL'}: {bad} unsafe or unstable accepts (must be 0)")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
