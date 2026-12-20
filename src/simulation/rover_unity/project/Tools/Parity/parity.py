#!/usr/bin/env python3
"""Parity test: rover_drive_control's Python WheelController against the C# port (MobilityPid.cs).

Drives both with the same input sequences and fails if any output differs by more than 1e-9:
  clean   4000 steps: setpoint sweeps, noisy feedback, holds, saturation, resets, with and without
          a measured steering rate
  faults  the same plus inputs that are not finite (NaN and infinite setpoints, measurements and
          rates, a NaN, zero and negative dt); the loops must give zero effort exactly like pid.py
  signs   negative zero setpoints with zero_setpoint_eps 0
  huge    finite but absurd inputs (1e308 setpoints, measurements and rates, a huge and an infinite
          dt) that overflow inside a loop; both must reset and carry on with finite outputs
  shape   rover_drive_adapter_kit DutyShaper.shape (deadband, max_duty) and the effort timeout
          rule, which MobilityBridge applies in setpoint mode

  hold    the effort hysteresis (start_effort, stop_effort) over sequences of noisy efforts
  values  the inspector defaults of MobilityBridge.cs (deadband, max_duty, effort_timeout,
          start_effort, stop_effort) and the wheel order equal rover_unity/config/unity_drive.yaml
          (the shaping values and command_order of unity_adapter)

  python3 parity.py [path/to/MobilityPid.cs]

Needs the Unity editor's bundled Roslyn compiler and .NET runtime: set UNITY_EDITOR to the editor
folder (default ~/Unity/Hub/Editor/6000.1.17f1/Editor). The editor is not started.
"""

import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[5]
for pkg in (
    "controls/mobility/rover_drive_control",
    "controls/mobility/rover_drive_adapter_kit",
    "controls/mobility/rover_drive_kinematics",
    "common/rover_node_kit",
):
    sys.path.insert(0, str(REPO / "src" / pkg))

from rover_drive_adapter_kit.command.duty_shaper import DutyShaper  # noqa: E402
from rover_drive_control.loops.wheel_controller import WheelController  # noqa: E402
from rover_drive_control.pid.pid_gains import PidGains as PIDGains  # noqa: E402

UNITY = Path(os.environ.get("UNITY_EDITOR", Path.home() / "Unity/Hub/Editor/6000.1.17f1/Editor"))
CS = (
    Path(sys.argv[1])
    if len(sys.argv) > 1
    else HERE.parent.parent / "Assets/Scripts/CoupledDiff/MobilityPid.cs"
)
WHEELS = ["fl", "fr", "bl", "br"]
NAMES = [f"{w}_steer" for w in WHEELS] + [f"{w}_drive" for w in WHEELS]
NAN, INF = math.nan, math.inf


def make_controller(zero_eps=1e-3):
    steer = PIDGains(
        kp=1.8,
        ki=0.8,
        kd=0.08,
        kr=0.15,
        i_limit=0.4,
        deadzone=0.004,
        d_filter_tau=0.01,
        slew_rate=40.0,
        zero_setpoint_eps=zero_eps,
    )
    drive = PIDGains(
        kp=0.1,
        ki=0.6,
        kv=0.0625,
        i_limit=0.4,
        hold_i_limit=0.3,
        zero_setpoint_eps=zero_eps,
    )
    over = {
        "br_drive": PIDGains(
            kp=0.35,
            ki=0.5,
            kv=0.06,
            i_limit=0.4,
            out_limit=0.8,
            zero_setpoint_eps=zero_eps,
        )
    }
    return WheelController(
        WHEELS, steer, drive, cos_scaling=True, per_joint_gains=over, steer_release=0.035
    )


# (first step, last step excluded, field, index, value): faults of the "faults" case
FAULTS = [
    (600, 610, "pos", 1, NAN),
    (1200, 1205, "vel", 2, NAN),
    (1800, 1805, "pos", 0, INF),
    (2000, 2005, "sp_s", 3, NAN),
    (2400, 2410, "srate", 0, INF),
    (2400, 2410, "srate", 1, NAN),
    (2600, 2601, "dt", None, NAN),
    (2601, 2602, "dt", None, 0.0),
    (2602, 2603, "dt", None, -1.0),
    (2800, 2805, "sp_d", 1, NAN),
    (3000, 3003, "vel", 0, -INF),
    (3300, 3305, "sp_s", 2, -INF),
    (3500, 3503, "pos", 3, -INF),
    (3500, 3503, "pos", 2, NAN),
]


BIG = 1e308
# the same for the "huge" case: finite values that overflow an error, a rate or a state
HUGE = [
    (300, 303, "sp_s", 0, BIG),
    (300, 303, "pos", 0, -BIG),
    (500, 501, "sp_d", 0, BIG),
    (500, 501, "vel", 0, -BIG),
    (700, 701, "vel", 1, BIG),
    (900, 903, "vel", 3, -BIG),
    (1100, 1101, "pos", 1, BIG),
    (1300, 1305, "sp_d", 2, -BIG),
    (1700, 1701, "srate", 2, BIG),
    (1900, 1903, "sp_rate", 3, BIG),
    (2100, 2101, "pos", 2, BIG),  # 2000 to 2999: no measured rate, so the finite difference
    (2300, 2301, "sp_s", 1, -BIG),
    (2600, 2601, "dt", None, INF),
    (2700, 2701, "dt", None, BIG),
    (2800, 2802, "pos", 3, 1e307),
]


def inject(k, step, faults=FAULTS):
    """Put the bad values of a case into step k where it falls in a window."""
    for first, last, field, index, value in faults:
        if first <= k < last:
            if index is None:
                step[field] = value
            else:
                step[field][index] = value
    if 2200 <= k < 2210:
        step["sp_rate"][2] = NAN if k % 2 else INF


def run_case(kind, n=4000, dt=0.005):
    """Returns (config, steps, python outputs)."""
    rnd = random.Random(7)
    ctl = make_controller(0.0 if kind == "signs" else 1e-3)
    cfg = ctl.config()
    steps, out = [], []
    th = [0.0] * 4
    om = [0.0] * 4
    for k in range(n):
        t = k * dt
        sweep = (k // 800) % 2 == 0
        sp_s = [0.9 * math.sin(0.7 * t + i) if sweep else 0.0 for i in range(4)]
        sp_rate = [0.63 * math.cos(0.7 * t + i) if sweep else 0.0 for i in range(4)]
        sp_d = [6.0 * math.sin(0.3 * t) if (k // 500) % 3 else 0.0 for _ in range(4)]
        if kind == "signs":
            sp_s = [-0.0 if (k // 50) % 2 else 0.0 for _ in range(4)]
            sp_d = [-0.0 if (k // 70) % 2 else 0.0 for _ in range(4)]
        th = [a + 0.02 * (s - a) + rnd.gauss(0, 0.003) for a, s in zip(th, sp_s, strict=False)]
        if kind == "stops":
            # a steering error beyond pi, as a wheel at one stop with the target at the other:
            # the error is the plain difference, so the effort pushes back through zero
            sp_s = [2.0 if ((k // 400) + i) % 2 else -2.0 for i in range(4)]
            th = [-s + rnd.gauss(0, 0.003) for s in sp_s]
        om = [w + 0.05 * (s - w) + rnd.gauss(0, 0.05) for w, s in zip(om, sp_d, strict=False)]
        no_rate = (k // 1000) == 2  # exercise the finite difference
        srate = [NAN if no_rate else r + rnd.gauss(0, 0.01) for r in sp_rate]
        step = {
            "sp_s": sp_s,
            "sp_rate": sp_rate,
            "sp_d": sp_d,
            "pos": list(th),  # a copy: an injected value does not stay in the simulated wheel
            "srate": srate,
            "vel": list(om),
            "reset": k in (1500, 3200),
        }
        if kind == "faults":
            inject(k, step)
        elif kind == "huge":
            inject(k, step, HUGE)
        if step["reset"]:
            ctl.reset()
        sp = {f"{w}_steer": step["sp_s"][i] for i, w in enumerate(WHEELS)}
        sp.update({f"{w}_drive": step["sp_d"][i] for i, w in enumerate(WHEELS)})
        pos = {f"{w}_steer": step["pos"][i] for i, w in enumerate(WHEELS)}
        vel = {f"{w}_drive": step["vel"][i] for i, w in enumerate(WHEELS)}
        vel.update({f"{w}_steer": step["srate"][i] for i, w in enumerate(WHEELS)})
        rates = {f"{w}_steer": step["sp_rate"][i] for i, w in enumerate(WHEELS)}
        u = ctl.update(sp, pos, vel, step.get("dt", dt), rates)
        if not all(math.isfinite(v) for v in u.values()):
            sys.exit(f"PARITY FAIL: pid.py gave a value that is not finite at step {k} of {kind}")
        out.append([u[j] for j in NAMES])
        steps.append(step)
    return cfg, steps, out


def encode(x):
    """JSON text of a nested value, with non finite numbers as strings."""
    if isinstance(x, float) and not math.isfinite(x):
        return json.dumps("nan" if math.isnan(x) else "inf" if x > 0 else "-inf")
    if isinstance(x, dict):
        return "{" + ",".join(f"{json.dumps(k)}:{encode(v)}" for k, v in x.items()) + "}"
    if isinstance(x, list | tuple):
        return "[" + ",".join(encode(v) for v in x) + "]"
    return json.dumps(x)


def shape_inputs():
    """(u, deadband, max_duty) rows for DutyShaper.shape, (age, timeout) rows for the timeout."""
    us = [0.0, -0.0, 0.0004, 0.0011, 0.3, -0.5, 0.9, 0.9999, 1.0, -1.0, 1.7, -3.0, NAN, INF, -INF]
    scalings = [(0.0, 1.0), (0.05, 0.9), (0.0, 0.4), (0.2, 1.0), (0.3, 0.35)]
    shape = [[u, db, mx] for db, mx in scalings for u in us]
    ages = [[a, 0.25] for a in (-1.0, 0.0, 0.1, 0.25, 0.2500001, 3.0)]
    return shape, ages


def hold_inputs():
    """Sequences of efforts, each with (deadband, max_duty, start, stop), state kept along one."""
    rnd = random.Random(3)
    noisy = [0.002 + rnd.gauss(0, 0.0008) for _ in range(300)]
    ramp = [0.02 * math.sin(k / 15.0) for k in range(300)]
    odd = [0.0, -0.0, NAN, 0.01, 0.0015, -0.0015, INF, 0.0004, -0.0004, 1.0, 0.0, 0.5, -0.003]
    rows = []
    for cfg in ([0.05, 0.9, 0.01, 0.005], [0.0, 0.4, 0.002, 0.0005], [0.2, 1.0, 1e-3, 1e-3]):
        rows += [{"cfg": cfg, "us": us} for us in (noisy, ramp, odd)]
    # no deadband and full duty: nothing to hold, the effort passes
    rows.append({"cfg": [0.0, 1.0, 0.01, 0.005], "us": noisy})
    return rows


def run_hold(rows):
    out = []
    for row in rows:
        on = False
        for u in row["us"]:
            duty, on = DutyShaper.held(u, on, *row["cfg"])
            out.append(duty)
    return out


def cs_defaults():
    """The inspector defaults of the bridge, read from its source: they cannot be compiled here."""
    text = (CS.parent / "MobilityBridge.cs").read_text()
    found = {}
    for name in ("deadband", "max_duty", "effort_timeout", "start_effort", "stop_effort"):
        m = re.search(rf"public float {name}\s*=\s*([-0-9.eE]+)f;", text)
        found[name] = float(m.group(1)) if m else None
    return found


def cs_wheels():
    m = re.search(r"Wheels\s*=\s*\{([^}]*)\}", CS.read_text())
    return re.findall(r'"(\w+)"', m.group(1)) if m else []


def check_values():
    """C# defaults and wheel order against unity_drive.yaml; returns the problems found."""
    path = REPO / "src/simulation/rover_unity/config/unity_drive.yaml"
    blocks = yaml.safe_load(path.read_text())
    yml = blocks["unity_adapter"]["ros__parameters"]
    boards = yml  # the shaping of the duties is in the adapter block
    problems = []
    for name, value in cs_defaults().items():
        if name not in boards:
            problems.append(f"{name} is not in the unity_adapter settings")
        elif value is None or abs(value - float(boards[name])) > 1e-6:
            problems.append(f"{name}: C# {value}, unity_drive.yaml {boards[name]}")
    cs_order = cs_wheels()
    if list(yml.get("command_order", [])) != cs_order:
        # MobilityBridge reads the effort array in the order of MobilityPid Wheels
        problems.append(
            f"command_order: C# {cs_order}, unity_drive.yaml {yml.get('command_order')}"
        )
    return problems


def build_and_run(cases_json):
    work = Path(tempfile.mkdtemp(prefix="mobility_parity_"))
    (work / "in.json").write_text(cases_json)
    runtime = UNITY / "Data/NetCoreRuntime/shared/Microsoft.NETCore.App"
    fw = runtime / sorted(os.listdir(runtime))[-1]
    refs = [
        f"-r:{fw / f}"
        for f in os.listdir(fw)
        if f.endswith(".dll")
        and (f.startswith("System.") or f in ("netstandard.dll", "mscorlib.dll"))
    ]
    exe = work / "parity.dll"
    (work / "csc.rsp").write_text(
        "\n".join(
            [
                "-nologo",
                "-nostdlib+",
                "-target:exe",
                "-nullable:disable",
                f"-out:{exe}",
                *refs,
                str(CS),
                str(HERE / "ParityMain.cs"),
            ]
        )
    )
    dotnet = UNITY / "Data/NetCoreRuntime/dotnet"
    csc = UNITY / "Data/DotNetSdkRoslyn/csc.dll"
    r = subprocess.run([dotnet, csc, f"@{work / 'csc.rsp'}"], capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout, r.stderr)
        sys.exit("C# build failed")
    (work / "parity.runtimeconfig.json").write_text(
        json.dumps(
            {
                "runtimeOptions": {
                    "tfm": "net6.0",
                    "framework": {"name": "Microsoft.NETCore.App", "version": fw.name},
                }
            }
        )
    )
    r = subprocess.run([dotnet, exe, work / "in.json"], capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout[-2000:], r.stderr[-2000:])
        sys.exit("C# run failed")
    lines = r.stdout.strip().split("\n")
    return [json.loads(x) for x in lines]


def main():
    kinds = ("clean", "faults", "signs", "huge", "stops")
    cases, py = [], []
    for kind in kinds:
        cfg, steps, out = run_case(kind)
        cases.append({"config": cfg, "dt": 0.005, "steps": steps})
        py.append(out)
    shape, ages = shape_inputs()
    hold = hold_inputs()
    cs, cs_shape, cs_fresh, cs_hold = build_and_run(
        encode({"cases": cases, "shape": shape, "fresh": ages, "hold": hold})
    )
    failed = False
    for kind, a_rows, b_rows in zip(kinds, py, cs, strict=False):
        worst, where = 0.0, None
        if len(a_rows) != len(b_rows):
            failed = True
        for k, (a, b) in enumerate(zip(a_rows, b_rows, strict=False)):
            for i, (x, y) in enumerate(zip(a, b, strict=False)):
                d = abs(x - y) if math.isfinite(y) else INF
                if d > worst:
                    worst, where = d, (k, i)
        nonzero = sum(1 for row in a_rows for v in row if v != 0.0)
        print(
            f"{kind}: {len(a_rows)} steps x 8 joints, nonzero outputs {nonzero}, "
            f"worst |python - C#| = {worst:.3g}"
            + (f" at step {where[0]} {NAMES[where[1]]}" if where else "")
        )
        failed = failed or worst > 1e-9
    py_shape = [DutyShaper.shape(*row) for row in shape]
    worst = max(abs(a - b) for a, b in zip(py_shape, cs_shape, strict=True))
    nonzero = sum(1 for v in py_shape if v != 0.0)
    print(f"shape: {len(shape)} efforts, nonzero {nonzero}, worst |python - C#| = {worst:.3g}")
    failed = failed or worst > 1e-9 or len(cs_shape) != len(shape)
    py_fresh = [0.0 <= a <= t for a, t in ages]
    print(f"fresh: {len(ages)} ages, {'equal' if py_fresh == cs_fresh else 'DIFFERENT'}")
    failed = failed or py_fresh != cs_fresh
    py_hold = run_hold(hold)
    worst = max(abs(a - b) for a, b in zip(py_hold, cs_hold, strict=True))
    nonzero = sum(1 for v in py_hold if v != 0.0)
    print(f"hold: {len(py_hold)} efforts, nonzero {nonzero}, worst |python - C#| = {worst:.3g}")
    failed = failed or worst > 1e-9 or len(cs_hold) != len(py_hold)
    problems = check_values()
    print(f"values: {'equal to unity_drive.yaml' if not problems else 'DIFFERENT'}")
    for line in problems:
        print("  " + line)
    failed = failed or bool(problems)
    if failed:
        sys.exit("PARITY FAIL")
    print("PARITY OK")


if __name__ == "__main__":
    main()
