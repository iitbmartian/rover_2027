---
name: test
description: >-
  Writes ROS 2 tests, records bags and builds with colcon. Use to add or fix tests, record or replay data, or
  when a build misbehaves.
---

# Testing, recording and building

Tests use fakes, recorded bags or the simulator. A person flashes, powers and moves real hardware.

## Which layer

Tests of `src/<group>/<package>` live in `src/tests/<group>/<package>`. Every test file carries one marker:
`pytestmark = pytest.mark.unit`. Pick the lowest layer that can show the behaviour.

| Marker | Needs | Tests |
|---|---|---|
| `unit` | no running ROS | rules, maths, state machines, files |
| `ros` | nodes in this process with fake neighbours | topics, services, parameters, timeouts, contract |
| `rostest` | real processes from a launch file | launch wiring, startup, shutdown, exit codes |
| `sim` | a running simulator, left out of CI | behaviour that needs physics and the whole stack |

Logic that is hard to test inside a node moves to a class in a plain module ([ros2:nodes](../nodes/SKILL.md)).
Patterns for each layer: [references/layers.md](references/layers.md).

## Commands

| Goal | Command |
|---|---|
| everything | `./rover test` |
| one package | `./rover test <package>` |
| one layer | `./rover test --layer unit` (`ros`, `rostest`, `sim`) |
| coverage | `./rover test <package> --cov` |
| build | `./rover build [package ...]` |
| extra colcon arguments | after `--`: `./rover build <package> -- --event-handlers console_direct+` |
| see what would run | `./rover --dry-run test <package>` |

Building and result files: [references/colcon.md](references/colcon.md). Recording and replay:
[references/rosbag.md](references/rosbag.md).

## Rover helpers

`rover_test_utils` provides the `ros` fixture, `Probe` as a fake neighbour, `wait_for`, `ClockPublisher`,
`NodeProcess`, `contract_problems` and `unknown_parameters`. Its
[README](../../../../../src/tests/rover_test_utils/README.md) is the list and the rules.

`./rover check` runs `test_check`, which asks for:

| Package holds | Required test |
|---|---|
| `contract.yaml` | one that calls `contract_problems` |
| `launch/*.launch.py` | a launch test, or a `sim` test |
| a parameter file | one that calls `unknown_parameters` |

## Writing a test

1. Name the behaviour and the layer.
2. For a bug, write the failing test first. Before a refactor, record behaviour with
   [code:characterize](../../../code/skills/characterize/SKILL.md).
3. Take expected values by hand or from a specification, written as literals.
4. Wait for a condition with a timeout. Fixed sleeps are only for proving that a node stays quiet.
5. Cover bad input: NaN, infinity, stale and missing messages, restart, shutdown.
6. Watch the test fail once, by breaking the code or the expectation.

## Check

```bash
./rover test <package>
./rover check
```

Report what ran, what passed and which layers stayed unrun.
