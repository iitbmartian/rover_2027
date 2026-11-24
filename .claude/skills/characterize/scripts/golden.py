#!/usr/bin/env python3
"""Record what a plain Python function or method returns over a grid of inputs, then compare later.

Record from the old code:
  golden.py record --file old/drive_pid.py --target DriveController.step --init '{"dt":0.01}' \
      --warmup '{"target_direction":1.0,"target_pwm":0.5,"quad":0}' \
      --grid '{"target_direction":[1.0,-1.0],"target_pwm":[0.0,0.5,1.0],"quad":[0,10,65535]}' \
      --out golden/drive_step.json
Check the new code against it:
  golden.py check --file new/drive_pid.py --target DriveController.step ... --golden golden/drive_step.json

Exit status is 1 when any output differs. A function that raises is recorded as an exception name,
so a fix that stops a crash shows up as a difference, which is the point: you review each one.
nan and inf are allowed in --grid. Standard library only. Use --tol for float tolerance.
"""

import argparse
import importlib.util
import itertools
import json
import math
import sys
from pathlib import Path

NS = {"__builtins__": {}, "nan": float("nan"), "inf": float("inf")}


def load(path):
    spec = importlib.util.spec_from_file_location("golden_target_mod", path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(Path(path).resolve().parent))
    spec.loader.exec_module(mod)
    return mod


def encode(x):
    """Make an output comparable and JSON safe."""
    if isinstance(x, float):
        if math.isnan(x):
            return {"float": "nan"}
        if math.isinf(x):
            return {"float": "inf" if x > 0 else "-inf"}
        return x
    if isinstance(x, (list, tuple)):
        return [encode(i) for i in x]
    if hasattr(x, "tolist"):
        return encode(x.tolist())
    if isinstance(x, dict):
        return {str(k): encode(v) for k, v in x.items()}
    if isinstance(x, (int, bool, str)) or x is None:
        return x
    return {"repr": repr(x)}


def same(a, b, tol):
    if isinstance(a, float) and isinstance(b, float):
        return math.isclose(a, b, rel_tol=tol, abs_tol=tol)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k], tol) for k in a)
    return a == b


def key_of(combo, names):
    return json.dumps([[n, encode(v)] for n, v in zip(names, combo)])


def run(args):
    mod = load(args.file)
    init, grid, warmup = (eval(s, NS) for s in (args.init, args.grid, args.warmup))
    names = list(grid)
    if "." in args.target:
        cls_name, meth = args.target.split(".", 1)
        cls = getattr(mod, cls_name)

        def call(kw):
            obj = cls(**init)
            if warmup:
                getattr(obj, meth)(**warmup)
            return getattr(obj, meth)(**kw)
    else:
        fn = getattr(mod, args.target)

        def call(kw):
            return fn(**kw)

    results = {}
    for combo in itertools.product(*(grid[n] for n in names)):
        kw = dict(zip(names, combo))
        try:
            out = {"returns": encode(call(kw))}
        except Exception as e:  # noqa: BLE001  recording the failure is the point
            out = {"raises": type(e).__name__}
        results[key_of(combo, names)] = out
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["record", "check"])
    ap.add_argument("--file", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--init", default="{}")
    ap.add_argument("--warmup", default="{}")
    ap.add_argument("--grid", required=True)
    ap.add_argument("--out")
    ap.add_argument("--golden")
    ap.add_argument("--tol", type=float, default=1e-9)
    a = ap.parse_args()
    results = run(a)
    if a.mode == "record":
        if not a.out:
            sys.exit("--out is required for record")
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps({"target": a.target, "cases": results}, indent=1))
        raised = sum("raises" in v for v in results.values())
        print(f"recorded {len(results)} cases to {a.out}, {raised} raised")
        return 0
    gold = json.loads(Path(a.golden).read_text())["cases"]
    diffs = [(k, gold[k], results.get(k)) for k in gold if not same(gold[k], results.get(k), a.tol)]
    missing = [k for k in results if k not in gold]
    print(f"compared {len(gold)} cases, {len(diffs)} differ, {len(missing)} not in the record")
    for k, old, new in diffs[:20]:
        inputs = ", ".join(f"{n}={v}" for n, v in json.loads(k))
        print(f"- {inputs}\n    recorded {old}\n    now      {new}")
    if len(diffs) > 20:
        print(f"... {len(diffs) - 20} more")
    return 1 if diffs else 0


if __name__ == "__main__":
    sys.exit(main())
