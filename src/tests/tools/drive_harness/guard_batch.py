#!/usr/bin/env python3
"""False and missed alarms of the dynamic mode's safety guard, offline. Needs the workspace
sourced, no ROS graph.

One drive wheel carrying a quarter of the rover through the real WheelController, DynamicLoops,
CbfFilter and ParkSupervisor, with the guard values of configs/mobility/nodes/dynamic.yaml and the
motor of rover_motors.yaml; the true motor differs (battery, winding), as the rover's will.
  normal driving   slopes 0 to 25 deg, climbs, stop-go, reversals, the tuner's steps, descents,
                   slip patches, noise, 20 Hz held feedback, delay: any alarm is a false alarm
  obstacles        walls and curbs: reported apart (the rover cannot get past them)
  overloads        loads above the stall torque, and climbs above the continuous rating: the
                   alarm must come, in 95 % of the cases at least
PASS needs 0 false alarms and a detection of 95 % or more.

  python3 src/tests/tools/drive_harness/guard_batch.py --n 400 --tp 100
"""

import argparse
import os
import random
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from guard_cases import R_W, RAMP, GuardCases  # noqa: E402
from harness_settings import HarnessSettings  # noqa: E402
from wheel_plant import Chain, Motor, WheelPlant  # noqa: E402

DT = 0.01


def run_case(c):
    s = HarnessSettings.dynamic()
    rng = random.Random(c["seed"])
    plant = WheelPlant(
        Motor.of("drive", c["v_bus"], c["r_scale"]), 0.3 + 107.5 / 4 * R_W**2, 0.5, 2.0
    )
    dyn, park = HarnessSettings.guarded_wheel(s, slow_feedback=c["hold"] > 1)
    dyn.guard.settings = {j: v for j, v in dyn.guard.settings.items() if j in dyn.guard.motors}
    chain = Chain(c["delay"], c["hold"], c["noise"], c["seed"])
    segs = GuardCases.profile(c, rng)
    ends = [sum(d for d, _, _ in segs[: i + 1]) for i in range(len(segs))]
    wall = rng.uniform(0.5, 2.0) if c["extra"] == "wall" else None
    curb = rng.uniform(0.3, 1.5) if c["extra"] == "curb" else None
    slip = (rng.uniform(0.2, 1.5), rng.uniform(0.5, 1.5)) if c["extra"] == "slip" else None
    res = dict(alarm_t=None, x_end=0.0, heat_max=0.0, v_back=0.0)
    x = sp = t = 0.0
    k_seg = 0
    while t < ends[-1]:
        while k_seg < len(segs) - 1 and t >= ends[k_seg]:
            k_seg += 1
        _, target, ramped = segs[k_seg]
        if not ramped:
            sp = target
        else:
            sp = min(target, sp + RAMP * DT) if target > sp else max(target, sp - RAMP * DT)
        w = chain.measure(plant.vel)
        u = dyn.update(
            {"fl_steer": 0.0, "fl_drive": sp},
            {"fl_steer": 0.0},
            {"fl_steer": 0.0, "fl_drive": w},
            DT,
        )["fl_drive"]
        u = chain.send(u)
        load = c["load"] + (30.0 if curb is not None and curb <= x < curb + 0.05 else 0.0)
        spinning = slip is not None and slip[0] <= x < slip[0] + slip[1]
        load *= 0.05 if spinning else 1.0
        before = plant.pos
        for _ in range(10):
            plant.step(u, DT / 10, load=-load)
            if wall is not None and x >= wall and plant.vel > 0.0:
                plant.vel = 0.0
        if not spinning:
            x += (plant.pos - before) * R_W
        res["heat_max"] = max(res["heat_max"], dyn.guard.j["fl_drive"].heat)
        res["v_back"] = max(res["v_back"], -plant.vel * R_W)
        if park.alarm is not None and res["alarm_t"] is None:
            res["alarm_t"] = t
            if not c["normal"]:  # the planner stops on the alarm
                segs[k_seg] = (segs[k_seg][0], 0.0, True)
        t += DT
    res["x_end"] = x
    return res


def job(args):
    seed, normal = args
    rng = random.Random(seed)
    s = HarnessSettings.dynamic()
    c = GuardCases.make(rng, normal, Motor.of("drive"), s.guard["drive"].i_cont)
    return c, run_case(c)


def report(out):
    normal = [(c, r) for c, r in out if c["normal"]]
    obstacles = [(c, r) for c, r in normal if c["extra"] in ("wall", "curb")]
    false = [(c, r) for c, r in normal if r["alarm_t"] is not None and (c, r) not in obstacles]
    over = [(c, r) for c, r in out if not c["normal"]]
    found = [(c, r) for c, r in over if r["alarm_t"] is not None]
    rate = len(found) / max(1, len(over))
    print(f"normal driving: {len(normal) - len(obstacles)} cases, false alarms {len(false)}")
    for c, r in false[:10]:
        print(
            f"  FALSE ALARM {c['kind']} {c['extra']} slope {c['slope']} v {c['v']:.2f} "
            f"hold {c['hold']} delay {c['delay']} at {r['alarm_t']:.1f} s"
        )
    alarms = sum(r["alarm_t"] is not None for _, r in obstacles)
    print(f"obstacles (walls, curbs): {len(obstacles)} cases, alarm in {alarms}")
    print(f"overloads: {len(over)} cases, detected {len(found)} ({100 * rate:.1f} %)")
    for c, r in [(c, r) for c, r in over if r["alarm_t"] is None][:10]:
        print(
            f"  MISSED {c['over']} load {c['load']:.1f} N m, Vbus {c['v_bus']:.1f}, "
            f"R x{c['r_scale']:.2f}, heat max {r['heat_max']:.2f}"
        )
    if found:
        t = sorted(r["alarm_t"] for _, r in found)
        print(f"  time to alarm: median {t[len(t) // 2]:.1f} s, max {t[-1]:.1f} s")
    ok = not false and rate >= 0.95
    print(
        f"-> {'PASS' if ok else 'FAIL'}: false alarms {len(false)} (must be 0), detection "
        f"{100 * rate:.1f} % (must be >= 95 %)"
    )
    return ok


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--n", type=int, default=400, help="normal driving cases")
    ap.add_argument("--tp", type=int, default=100, help="overload cases")
    ap.add_argument("--seed", type=int, default=1000)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args(argv)
    jobs = [(a.seed + i, True) for i in range(a.n)] + [
        (a.seed + 900000 + i, False) for i in range(a.tp)
    ]
    with Pool(a.jobs) as pool:
        out = pool.map(job, jobs, chunksize=2)
    return 0 if report(out) else 1


if __name__ == "__main__":
    sys.exit(main())
