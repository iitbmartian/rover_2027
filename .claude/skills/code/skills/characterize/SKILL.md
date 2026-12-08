---
name: characterize
description: >-
  Records what code does today before a move, split, refactor or port. Use for "capture current behaviour",
  "make sure nothing changes" or "add tests first".
argument-hint: "[module or package]"
---

# Characterizing behaviour

Write down what the code computes before changing its shape. This gives two things with different lifetimes.

| Layer | Holds | Lives | Purpose |
|---|---|---|---|
| permanent unit tests | 10 to 30 hand-checked cases per unit | `src/tests/unit/<group>/<package>/` | the package's real tests |
| one-off comparison | thousands of recorded outputs | `../porting/<package>/golden/`, local | shows old and new agree |

- Record from the code before the edit. For a port, that is the fresh clone under `../sources/`, at the commit in
  `inventory.md`, left unedited.
- Permanent tests stand alone: expected numbers are literals, free of any import or mention of old code.
- A wrong or unsafe old output (NaN becoming full throttle, a crash) goes to
  [bug:hunt](../../../bug/skills/hunt/SKILL.md). The test expects the correct value.
- Test logic directly and nodes with fakes. A person operates real hardware.

## Pick units

Pin controllers, kinematics, filters, framing and parsing, geometry, tiling and parameter handling. Skip glue.
Logic inside a node is recorded through the smallest callable that reaches it, with a note to extract it.

## Inputs

Take ranges from the defaults and limits in code and parameter files: speeds, angles, tick counts, `dt`. Add zero,
limits, sign changes, counter rollover and the first call. Keep NaN and infinity in a separate grid, since they
probe faults.

## Record

```bash
python3 -I .claude/skills/code/skills/characterize/scripts/golden.py record \
  --file <module.py> --target <func or Class.method> --init '{...}' --warmup '{...}' \
  --grid '{"param": [...]}' --out ../porting/<package>/golden/<name>.json
```

`--warmup` makes one priming call for code whose first call only stores state. Raised exceptions are recorded
too. For a module that imports ROS packages, source ROS and drop `-I`.

Spot check a dozen cases by physics or maths, such as the wheel speed for a known stick position. A surprise is a
question or a bug to settle before it is preserved.

## Keep tests

1. Write `pytest` tests with `pytestmark = pytest.mark.unit`, plain asserts, fixed numbers and `pytest.approx`.
   Cover hand-checked ordinary cases, the corners, one rollover or first-call case and parameter changes, with no
   ROS import. Until the new package exists, draft them in `../porting/<package>/golden/`.
2. For state that builds up (a PID integral, a Kalman estimate), add a sequence of tens of steps with a known
   input profile and check the end state. The grid covers single steps only.
3. For behaviour that lives in a node, feed a fixed message sequence from a fake publisher
   ([test:write](../../../test/skills/write/SKILL.md)). Assert values, count, timing within a tolerance and what
   happens when input stops.
4. Note which behaviour only hardware can show.

A few well-chosen cases serve better than a large unexplained grid, which belongs in the comparison.

Report in `../porting/<package>/characterization.md`: units, grids, golden file names, questions, suspected bugs
and what is uncovered. Reply in a few lines.

## Compare

After the change, run `check` with the same `--target`, `--init`, `--warmup` and `--grid`:

```bash
python3 -I .claude/skills/code/skills/characterize/scripts/golden.py check \
  --file <new module.py> --target <...> --grid '{...}' --golden ../porting/<package>/golden/<name>.json
```

It exits 1 on any difference. Explain each as an intended fix (with the bug id) or a mistake to correct. Confirm
that the compared count matches the recorded count and that 0 cases are missing from the record. The default
tolerance is 1e-9. Loosen it with `--tol` only for filters or solvers, and say why.
