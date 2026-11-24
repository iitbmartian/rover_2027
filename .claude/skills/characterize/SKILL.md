---
name: characterize
description: Pin down what existing ROS 2 code actually does with tests, before refactoring or porting it, so a restructure cannot silently change behavior. Use this whenever the user is about to port, refactor, clean up, split, merge or "make SOLID" a controller, kinematics, filter, CAN or framing code, tiling or any logic that has little or no real tests, or asks to "capture current behavior", "make sure nothing changes" or "add tests first", even if they do not use the word characterization. Records outputs of the old code over a grid of inputs, writes permanent hand-checked unit tests for the new package, and keeps a one-off old-versus-new comparison.
---

# characterize

Step 4 of porting. Old code has to be moved, split and cleaned. Tests written first tell you that you
did not change what it computes. This skill produces two things, with different lifetimes.

| Layer | What | Lives | Purpose |
|---|---|---|---|
| Permanent unit tests | 10 to 30 hand-checked cases per unit, self-contained | in the package's suite, `src/tests/rover_tests/<package>_tests/` | stay forever as the package's real tests |
| One-off comparison | thousands of recorded outputs of the old code | `../porting/<package>/golden/`, local | prove old and new agree, then are done |

## Ground rules

- Record from the fresh source clone under `../sources/`, at the commit in
  `inventory.md`. Do not edit the source.
- The permanent tests must not mention, import from or depend on the old code or its repo. They carry
  their expected numbers as literals.
- Do not freeze a bug. If an old output is wrong or unsafe (NaN becoming full throttle, a crash), do not
  write it as the expected value. Send it to `bug-hunt`, and use the correct value in the new test.
- Never touch hardware. Logic is tested directly, nodes with fakes.
- No tool or author credit lines. Prose uses commas and periods, no em dashes.

## Steps

1. **Pick the units.** From `inventory.md` list the pieces of logic worth pinning: controllers,
   kinematics, filters, framing and parsing, geometry, tiling, and parameter handling. Skip glue. If
   logic is stuck inside a node, note that the port will extract it, and characterize it through the
   smallest callable that reaches it.
2. **Choose realistic inputs.** Take ranges from the defaults and limits in the code and parameter
   files (speeds, angles, tick counts, dt), not only extremes. Add the corners that matter: zero,
   limits, sign changes, counter rollover, the first call. Keep NaN and infinity in a separate grid,
   since they probe faults and usually do not belong in the golden set.
3. **Record the old behavior** (standard library only):
   ```
   python3 -I .claude/skills/characterize/scripts/golden.py record \
     --file <source module.py> --target <func or Class.method> --init '{...}' --warmup '{...}' \
     --grid '{"param":[...], ...}' --out ../porting/<package>/golden/<name>.json
   ```
   `--warmup` makes one priming call on the same instance for code whose first call only stores state.
   The record notes calls that raise as well as values returned.
4. **Read the recording.** Spot check a dozen cases by reasoning about the physics or the maths, for
   example a known wheel speed for a known stick position. Anything surprising is a question, or a bug
   for `bug-hunt`, not a fact to preserve.
5. **Write the permanent tests** for the new package (draft in `porting/<package>/golden/` until the
   package exists, then move them into its suite, `src/tests/rover_tests/<package>_tests/`). Use `pytest` and plain asserts, with fixed numbers
   and `pytest.approx` for floats. Cover: ordinary cases with hand-checked answers, the corners from
   step 2, one rollover or first-call case, and parameter changes. Test the logic directly, with no ROS
   import, so it runs anywhere.
6. **Node level, when behavior lives in the node.** Feed a fixed message sequence through a fake
   publisher, in a `launch_testing` or `rclpy` test, and assert on the messages that come out: values,
   count, timing within a tolerance, and what happens when input stops. Keep it small. Record in the
   report which behavior can only be checked on hardware.
7. **Report** in `porting/<package>/characterization.md`: units covered, grids used, the golden file
   names, questions and suspected bugs found, and what is left uncovered. Reply in a few lines.

## After the port

Run the comparison against the new code with the same arguments and the golden file:

```
python3 -I .../golden.py check --file <new module.py> --target ... --grid ... --golden <file>
```

It exits 1 on any difference and lists them. Explain each difference as either an intended fix
(point to the bug id) or a mistake to correct. `port-verify` runs this step.

## Judgement calls

- A small set of well-chosen cases beats a huge unexplained grid. The large grid is for the one-off
  comparison only.
- Tolerances: default to 1e-9 for pure arithmetic. Use looser values only for filters or solvers, and
  say why.
- If the old code is stateful, the grid covers single steps from a primed state. Add a short sequence
  test (tens of steps with a known input profile) for state that builds up, such as a PID integral or a
  Kalman estimate, and check the end state.
