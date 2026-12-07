---
name: fix
description: >-
  Fixes a reproduced bug with a regression test. Use to fix, patch or repair a bug, crash or failing test, to
  "fix what you found", or for review findings.
argument-hint: "[bug, test or package]"
---

# Fixing bugs

Turn a confirmed bug into fixed code and a test that catches its return. A request to fix covers the clear fixes.
During a port, fix what the approved plan lists. Code follows
[code:principles](../../../code/skills/principles/SKILL.md), prose
[write:content](../../../write/skills/content/SKILL.md).

A fix that [plan:work](../../../plan/skills/work/SKILL.md#when-to-plan) lists as planned is approved there and built
by [execute:build](../../../execute/skills/build/SKILL.md). Its writers take Evidence through Smallest fix, and the
lead does Prove and Record. A board fault follows the firmware change skill:
[STM32](../../../firmware/skills/stm32-change/SKILL.md), [ESP32](../../../firmware/skills/esp32-change/SKILL.md).

## Evidence

- Start from `../porting/<package>/bugs.md` or a failing test. For a suspicion, run
  [bug:hunt](../hunt/SKILL.md) first.
- Edit code under `src/`. Clones in `../sources/` stay as they are. For code still to be ported, port the package
  first, or ask.
- Tests use fakes, bags or the simulator. A person operates real hardware.

## Ask or fix

Read the entry: failing test, cause, proposed fix, handling. Ask the maintainer, with a recommended answer and
the alternative, when the handling is `question` or you doubt the intended behaviour. Examples: a default that
alters how the rover drives, stop against hold-last, a changed message, topic or package boundary.

## Test first

The cycle and names are in [test:write](../../../test/skills/write/SKILL.md).

Before the first edit, record the base tree for the review with `in_jazzy.py sync`
([execute:verify](../../../execute/skills/verify/SKILL.md)).

1. Move the test from `../porting/<package>/bug_tests/` into `src/tests/<layer>/<group>/<package>/`, or use the one there.
2. Name it for the behaviour: `test_nan_throttle_commands_zero`.
3. Run it and see it fail for the stated reason.

## Smallest fix

- Each further edge case found on the way gets its own failing test first.
- Remove the cause. Two bugs with one cause get one fix and a test for each symptom.
- Validate bad input where it enters and choose the fail-safe result (zero command, refuse to start, drop the
  message). Say which in a one-line comment with the reason.
- Keep unrelated refactoring for its own change.
- A new parameter gets a config file value that keeps current behaviour, and a README line.
- A test changes only when the test itself was wrong, and the report says why.

## Prove

Run [execute:verify](../../../execute/skills/verify/SKILL.md). The commands for one package
([on Windows](../../../repo/skills/start/references/windows.md)):

```bash
./rover build <package>
./rover test <package>
./rover test lint        # ruff and repository rules
```

`./rover test` runs the package's suite in `src/tests`: the `unit`, `ros` and `rostest` layers and its gtests.
**Evidence is a test count above zero that includes the new test, with zero failures.** Read the count in the
summary table, and for C++ in the gtest results. A run with an empty table exits successfully, so the exit code alone is weak evidence. A `sim`
test runs with `./rover test sim <package>`.

**Normal behaviour stays the same.** For numeric logic, compare old and new outputs over ordinary inputs with
[code:characterize](../../../code/skills/characterize/SKILL.md), recording before the edit. A difference on a
normal input means the fix went too far: narrow it or ask.

A clearly safe fix that only hardware can confirm goes in, marked "unverified on hardware".

Then run [execute:review](../../../execute/skills/review/SKILL.md). Under `execute:build`, its review covers this.

## Record

1. Commit when the person asks, through [git:commit](../../../git/skills/commit/SKILL.md): one bug, or a few closely related ones, per commit, by
   [CONTRIBUTING.md](../../../../../CONTRIBUTING.md) (branch, gitmoji). The body gives the reason and the test
   name. Use the configured git identity. The message describes the code alone, free of old source
   names. Push when the person asks.
2. Update `bugs.md`: `fixed`, the test name, how it was verified, the commit id once there is one. Hardware checks
   stay listed as open.
3. Put changed behaviour in the package README or under `docs/`.
4. Report what was fixed and verified with its test count, what was asked or left open, and what is uncommitted or
   unpushed.
5. A cause that a rule would have stopped goes to [repo:learn](../../../repo/skills/learn/SKILL.md).

Work through the whole list. Stop for a `question` item, or at the
[loop limit](../../../repo/skills/start/references/loop.md#limit).
