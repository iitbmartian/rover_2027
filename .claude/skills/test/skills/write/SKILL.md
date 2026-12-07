---
name: write
description: >-
  Writes tests first: layer choice, edge cases, names, fakes, coverage and flaky tests. Use to add or fix a test,
  to build behaviour test-driven, or to pin a bug or edge case. Build and bag trouble: ros2:test.
---

# Write tests

**A test is written first and seen failing, then the code makes it pass.** Tests use fakes, recorded bags or the
simulator. A person flashes, powers and moves real hardware.

## Steps

1. Name the behaviour and list its edge cases ([edge-cases.md](references/edge-cases.md)).
2. Pick the lowest layer that shows each case.
3. Write the test, run it and see it fail for the expected reason ([tdd.md](references/tdd.md)).
4. Write the smallest code that passes, then tidy with the tests green.
5. Each edge case or bug found later gets its own failing test before its fix.
6. Run the stage and report counts, retries, skips and what stayed unrun.

Before a refactor, record behaviour with [code:characterize](../../../code/skills/characterize/SKILL.md).

## Layers

Tests of `src/<group>/<package>` live in `src/tests/<layer>/<group>/<package>/`. Each file carries one marker that
belongs to its folder.

| Folder | Marker | Tests |
|---|---|---|
| `unit/` | `unit` | plain classes: rules, maths, state machines, files, C++ logic and CAN sockets |
| `ros2/` | `ros` | nodes with fake neighbours: topics, services, parameters, timeouts, contract |
| `ros2/` | `rostest` | launch files as real processes: wiring, startup, shutdown, exit codes, node graph |
| `ros2/system/<name>/` | `rostest` | a whole launch against its `expectations.yaml`: startup, wiring, data flow, frames, stop on a fault |
| `sim/` | `sim` | behaviour that needs physics and the whole stack, run on a developer machine |

Logic that is hard to test inside a node moves to a plain class with `unit` tests
([ros2:nodes](../../../ros2/skills/nodes/SKILL.md)). Worked patterns: [layers.md](references/layers.md).

## Required tests

`./rover check` runs `test_check`:

| Package holds | Required |
|---|---|
| anything | a suite, and a `test_depend` line in `src/tests/support/rover_tests/package.xml` |
| `contract.yaml` | a test that calls `contract_problems` |
| a parameter file | a test that calls `unknown_parameters` |
| each launch and parameter file | a test that names it |

A change to what a system launch starts or connects updates its `expectations.yaml`
([system checks](../../../../../src/tests/README.md#system-checks)).

A firmware board requires `board.yaml`, `host.cpp` and its four test files. A rule script, runner or dependency
rule has its tests in `src/tests/tools/tests/` ([repo:ci](../../../repo/skills/ci/references/adding-a-check.md)).

## Firmware boards

Each board under `firmware/<chip>/<board>` has four tests in `src/tests/ros2/firmware/<board>/`: settings, frames,
talk and build. Follow [the firmware test guide](../../../../../src/tests/ros2/firmware/README.md) to add or run
them. Board logic stays in files free of chip calls, so these tests run it on a laptop.

## Coverage

CI merges the Python coverage of `unit` and `ros2`, launch files included, and fails when:

- under 90% of the changed statements ran, or
- a selected package is more than 0.5 points below its number on `main`.

`./rover test coverage [package ...]` judges the changed lines against `origin/main` locally. The comparison with
`main` happens in CI. Assert on behaviour: a line that runs unchecked still needs its assertion.

## Flaky tests

The runners run a failed test once more and list it as retried. A retried test that passed is flaky: report it,
then fix its cause, usually a fixed sleep, wall-clock timing or leftover nodes. Wait on a condition with a timeout.

## Run

| Goal | Command |
|---|---|
| unit stage | `./rover test unit [package ...]` |
| ros2 stage | `./rover test ros2 [package ...]` |
| one package, all but sim | `./rover test <package>` |
| simulator | `./rover test sim [package ...]` |
| rule and runner tests | `python3 -m pytest src/tests/tools/tests` |

Build first with `./rover build`. On Windows use `rover.cmd`.
[src/tests/README.md](../../../../../src/tests/README.md) explains every command.

## Check

1. Each new test failed once for the stated reason, and the output is shown.
2. Each listed case has a test, or a stated reason it stays open.
3. Expected values are literals worked out by hand or from a specification.
4. The stage ran more than zero tests, with zero failures.
5. `./rover test lint` passes.
