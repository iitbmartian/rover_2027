#!/usr/bin/env python3
"""Throw edge-case inputs at a plain Python function or method and report what breaks.

usage:
  fuzz_callable.py --file path/to/module.py --target signed_tick_delta
  fuzz_callable.py --file path/to/module.py --target DrivePID.update --init '{"kp":1,"ki":0,"kd":0}'
  fuzz_callable.py --file m.py --target Ctrl.step --init '{"dt":0.01}' --values '{"dt":[0.0,0.01]}'

Targets must be plain logic, not ROS nodes. A fresh instance is built for every call, so this finds
single-call faults (crashes, hangs, NaN handling). Use --warmup when the first call only primes state. Faults that need many calls in a row, such as
integrator windup or drift, need a hand-written sequence test instead.
Standard library only. Findings are leads to turn into tests, not verdicts.
"""

import argparse
import importlib.util
import inspect
import itertools
import math
import random
import signal
import sys
from collections import defaultdict
from pathlib import Path

NUMERIC_EDGES = [
    0,
    1,
    -1,
    0.0,
    1e-12,
    -1e-12,
    1e12,
    -1e12,
    float("nan"),
    float("inf"),
    float("-inf"),
    65535,
    65536,
    -65536,
]
WRONG_TYPES = [True, None, "", []]  # only with --types, mostly finds missing validation
CAP = 3000
TIMEOUT_S = 2


class Hang(Exception):
    pass


def _alarm(signum, frame):
    raise Hang()


def load(path):
    spec = importlib.util.spec_from_file_location("fuzz_target_mod", path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(Path(path).resolve().parent))
    spec.loader.exec_module(mod)
    return mod


def has_nan(x, depth=0):
    if isinstance(x, float):
        return math.isnan(x)
    if depth < 3 and isinstance(x, (list, tuple)):
        return any(has_nan(i, depth + 1) for i in x)
    if hasattr(x, "tolist") and depth < 3:
        try:
            return has_nan(x.tolist(), depth + 1)
        except Exception:
            return False
    return False


def non_finite(x, depth=0):
    if isinstance(x, float):
        return not math.isfinite(x)
    if depth < 3 and isinstance(x, (list, tuple)):
        return any(non_finite(i, depth + 1) for i in x)
    if hasattr(x, "tolist") and depth < 3:
        try:
            return non_finite(x.tolist(), depth + 1)
        except Exception:
            return False
    return False


def short(v):
    r = repr(v)
    return r if len(r) < 40 else r[:37] + "..."


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", required=True)
    ap.add_argument("--target", required=True, help="function, or Class.method")
    ap.add_argument(
        "--init",
        default="{}",
        help="constructor kwargs as a python dict literal (nan and inf allowed)",
    )
    ap.add_argument("--values", default="{}", help="per-parameter value lists, dict literal")
    ap.add_argument("--fixed", default="{}", help="parameters to hold at one value, dict literal")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument(
        "--warmup", default="{}", help="kwargs for one priming call on the same instance"
    )
    ap.add_argument("--types", action="store_true", help="also try None, strings, lists, bools")
    a = ap.parse_args()
    mod = load(a.file)
    ns = {"__builtins__": {}, "nan": float("nan"), "inf": float("inf")}
    init, values, fixed, warmup = (eval(s, ns) for s in (a.init, a.values, a.fixed, a.warmup))  # noqa: S307  local use

    if "." in a.target:
        cls_name, meth = a.target.split(".", 1)
        cls = getattr(mod, cls_name)

        def make():
            bound = getattr(cls(**init), meth)
            if warmup:
                try:
                    bound(**warmup)
                except Exception as e:  # noqa: BLE001
                    sys.exit(f"warmup call failed: {e!r}")
            return bound

        fn = getattr(cls, meth)
    else:
        fn = getattr(mod, a.target)

        def make():
            return fn

    params = [
        p
        for p in inspect.signature(fn).parameters.values()
        if p.name != "self"
        and p.kind in (p.POSITIONAL_ONLY, p.POSITIONAL_OR_KEYWORD, p.KEYWORD_ONLY)
    ]
    names = [p.name for p in params]
    default = NUMERIC_EDGES + (WRONG_TYPES if a.types else [])
    pools = [[fixed[n]] if n in fixed else values.get(n, default) for n in names]
    combos = list(itertools.product(*pools)) if math.prod(len(p) for p in pools) <= CAP else None
    if combos is None:
        rnd = random.Random(a.seed)
        combos = [tuple(rnd.choice(p) for p in pools) for _ in range(CAP)]
    signal.signal(signal.SIGALRM, _alarm)

    groups = defaultdict(list)
    swallowed, nonfinite, ok = [], [], 0
    for combo in combos:
        kw = dict(zip(names, combo))
        signal.alarm(TIMEOUT_S)
        try:
            out = make()(**kw)
        except Hang:
            groups["HANG (over %ds)" % TIMEOUT_S].append(kw)
            continue
        except Exception as e:  # noqa: BLE001  the point is to catch everything
            groups[f"{type(e).__name__}: {str(e)[:60]}"].append(kw)
            continue
        finally:
            signal.alarm(0)
        ok += 1
        if any(has_nan(v) for v in combo) and not has_nan(out) and out is not None:
            swallowed.append((kw, out))
        if non_finite(out) and not any(non_finite(v) for v in combo):
            nonfinite.append((kw, out))

    print(
        f"# Fuzz: {a.target}\n\nFile `{a.file}`, parameters {names}, {len(combos)} input sets, "
        f"{ok} returned, {sum(map(len, groups.values()))} raised or hung.\n"
    )
    print("## Exceptions and hangs\n")
    if not groups:
        print("none")
    for k, v in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        print(f"- **{k}**, {len(v)} inputs. Examples:")
        for kw in v[:3]:
            print("  - " + ", ".join(f"{n}={short(x)}" for n, x in kw.items()))
    print("\n## NaN went in, a normal-looking value came out\n")
    print("This hides a sensor fault. The caller gets a plausible number and cannot tell.\n")
    if not swallowed:
        print("none")
    for kw, out in swallowed[:5]:
        print("- " + ", ".join(f"{n}={short(x)}" for n, x in kw.items()) + f"  ->  {short(out)}")
    print(f"\n## Finite inputs, non-finite output ({len(nonfinite)})\n")
    for kw, out in nonfinite[:5]:
        print("- " + ", ".join(f"{n}={short(x)}" for n, x in kw.items()) + f"  ->  {short(out)}")
    if not nonfinite:
        print("none")


if __name__ == "__main__":
    main()
