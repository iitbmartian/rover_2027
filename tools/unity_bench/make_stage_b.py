#!/usr/bin/env python3
"""Build the stage B override file from a stage A autotune run.

    make_stage_b.py ~/.ros/mobility_autotune/autotune_unity_<time> [out.yaml]
(the path without .json/.yaml). It takes the gains that passed from <time>.yaml, the steering
observer's b0 and tau from <time>.json when the tuner offers them, and sets the diagnostics to
20 Hz for the plots. Without a run, `make_stage_b.py --none out.yaml` gives only the 20 Hz.
"""

import json
import os
import sys

import yaml

args = sys.argv[1:]
if not args:
    sys.exit(__doc__)
none = args[0] == "--none"
base = None if none else os.path.expanduser(args[0])
out = args[1] if len(args) > 1 else os.path.expanduser("~/unity_bench_bags/stage_b_params.yaml")

wc = {"diagnostics_rate": 20.0}
obs = {}
if base:
    with open(base + ".yaml") as f:
        cand = yaml.safe_load(f)
    for key, val in cand["wheel_controller"]["ros__parameters"].items():
        if isinstance(val, dict):
            wc[key] = val
    with open(base + ".json") as f:
        report = json.load(f)
    sug = (report.get("observer_steer") or {}).get("suggested")
    if sug:
        obs = {"observer": {"steer": {k: float(v) for k, v in sug.items()}}}
    # the plant of the fits: b0 = K / tau (rad/s^2 per duty), a = 1 / tau. The tuner's own observer
    # offer needs a clean nominal step, so the fits of the accepted loops give the models instead
    fits = {"steer": [], "drive": []}
    for j, r in report["joints"].items():
        if r["accepted"] and r.get("model"):
            fits[j.split("_")[1]].append((r["model"]["K"], r["model"]["tau"]))
    med = lambda xs: sorted(xs)[len(xs) // 2]  # noqa: E731
    if fits["steer"] and not sug:
        k, tau = med([a for a, _ in fits["steer"]]), med([b for _, b in fits["steer"]])
        obs = {"observer": {"steer": {"b0": round(k / tau, 1), "tau": round(tau, 4)}}}
    if fits["drive"]:
        k, tau = med([a for a, _ in fits["drive"]]), med([b for _, b in fits["drive"]])
        obs.setdefault("guard", {})["drive"] = {"b0": round(k / tau, 1), "a": round(1 / tau, 2)}
    print(
        "gains from the run:", ", ".join(k for k in wc if k != "diagnostics_rate") or "none passed"
    )
    print("observer and filter model from the fits:", obs or "none, dynamic.yaml's estimates stay")
os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out, "w") as f:
    yaml.safe_dump({"wheel_controller": {"ros__parameters": {**wc, **obs}}}, f, sort_keys=False)
print("wrote", out)
