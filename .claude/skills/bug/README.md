# bug skills

Finding faults with tests and fixing them with evidence.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [bug:hunt](#bughunt) | [SKILL.md](skills/hunt/SKILL.md) |
| [bug:fix](#bugfix) | [SKILL.md](skills/fix/SKILL.md) |

## bug:hunt

Writes tests that try to break code. A suspicion counts as a bug once a test reproduces it.

**When:** "Stress", "fuzz", "harden" or "what could go wrong", and the bug step of a port. A fault seen on a running
system starts with `ros2:debug`.

**Steps**

1. Say which code and commit are under test, and leave that code unchanged.
2. Trace the command and input paths and write testable suspicions.
3. Break plain logic with the fuzzer, state with sequences and nodes with fakes.
4. Confirm each bug with a failing test and rank its severity.

**The person:** Answers questions on intended behaviour and runs any hardware check.

**Outputs:** `../porting/<package>/bugs.md`, failing tests, and a list of what stayed untested.

| File | Open it |
|---|---|
| [failure-modes.md](skills/hunt/references/failure-modes.md) | when forming suspicions |
| [fuzz_callable.py](skills/hunt/scripts/fuzz_callable.py) | to throw edge inputs at one plain function or method |

## bug:fix

Turns a confirmed bug into fixed code and a test that catches its return.

**When:** A bug, crash, failing test or review finding to repair. A planned fix goes through `plan:work` and
`execute:build`.

**Steps**

1. Start from a failing test, or run `bug:hunt`.
2. Ask when intended behaviour or a default is in doubt.
3. See the test fail, then make the smallest fix.
4. Prove it with a test count above zero, and confirm normal behaviour is unchanged.
5. Run `execute:review` and record the result.

**The person:** Answers behaviour questions, asks for commits and pushes, and confirms on hardware.

**Outputs:** Fixed code, a regression test, an updated `bugs.md` and a report with the test count.
