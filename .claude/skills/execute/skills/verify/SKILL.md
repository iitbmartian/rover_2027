---
name: verify
description: >-
  Runs the checks as CI does: "run the tests", "does it build", "will CI pass". Signing off a ported package:
  port:verify. Opening the PR: git:pull-request.
argument-hint: "[packages]"
---

# Verify the working tree

## When

Any code change, and any question about build or test state. Commands, environment and limits of this repository are
in [docs/verification](../../../../../docs/verification/README.md): read it first. How tests are written is
[test:write](../../../test/skills/write/SKILL.md), and what CI runs is
[repo:ci](../../../repo/skills/ci/SKILL.md).

## Honest results

Every rung has one of four results.

| Result | Means |
|---|---|
| passed | ran on this tree, exit 0, and for a test rung more than zero tests with zero failures |
| failed | ran and failed |
| skipped | the count and the reason |
| not run | what it needs |

- Read the counts. An exit status of 0 can hide skipped tests and an empty table.
- A skipped test stays out of the passed count.
- The simulator runs (`--sim`) when the person asks, and for a
  [significant change](../../../git/skills/pull-request/SKILL.md#simulator).
- A retried test is reported as flaky.
- A person runs everything that needs hardware.
- The person asks for each commit and push.

## Run

From the repository root, with Git, Docker and Python 3 (`py -3` on Windows):

```bash
J=src/tests/tools/local/in_jazzy.py
python3 $J setup                              # once, and after dependency changes
python3 $J ladder --topic <topic>             # cached build, changed packages and dependents
python3 $J ladder --topic <topic> --clean     # empty build, for the final result
python3 $J ladder --packages <package>        # a chosen scope
python3 $J run -- tools/rover test <package>      # any one command in the copy
python3 $J sync                               # the tree id of the current content
python3 $J diff <tree> --name-only            # what changed since a tree
```

The checkout is only read: edits made in the container stay in the copy. Hook auto-fixes come back as
`lint-changes.patch`, for the file's owner to apply.

When the script prints `not run`, report that line and what it needs. On Ubuntu 24.04 with Jazzy, the `rover`
commands run directly. For one stage on Windows, `tools\rover.cmd test <stage>` uses the same container.

## Rungs

lint (ruff included), rules, tools, build, unit, ros, rostest, gtest, then sim with `--sim`. A failed rung stops the
later ones, and lint and rules both run. Hardware, board code and Unity are listed for a person. Board code has its own checks in
[firmware:stm32-change](../../../firmware/skills/stm32-change/SKILL.md) and
[firmware:esp32-change](../../../firmware/skills/esp32-change/SKILL.md#check).

For an unclear failure, load [ros2:debug](../../../ros2/skills/debug/SKILL.md). Fix the code, or correct a wrong
test and state why.

## Evidence

Read [references/evidence.md](references/evidence.md) before reporting.

A big change also gets a tracked [test report](../../../git/skills/pull-request/SKILL.md#test-report).

## Check

1. The tree in `summary.md` equals the tree `sync` prints now.
2. The report holds the rung table, with skipped and not run beside passed.
3. Each failure that predates the change is labelled so, with its evidence.
