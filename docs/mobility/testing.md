# Testing

Tests are never inside a package. The tests of `src/<group>/<package>` are in `src/tests/<layer>/<group>/<package>/`
([src/tests/README.md](../../src/tests/README.md)). Hardware tests use fakes, recorded bags or the simulator, and a person
runs anything on the real rover.

## Commands

```bash
rover build rover_drive_control
rover test rover_drive_control          # unit and ros2 tests of one package
rover test unit rover_drive_kinematics  # one stage, named packages
rover test ros2 rover_drive_control
rover test lint                         # hooks and repository rules
```

## Suites

| Package | Layer | Folder | Covers |
|---|---|---|---|
| `rover_drive_control` | unit | `src/tests/unit/controls/mobility/rover_drive_control` | steering session and modes, loops and PID, drive state, stale wheels and log, remote reset, odometry and model joints, health rules and rows, limits parity, launch file |
| `rover_drive_control` | unit, dynamic mode | same folder | `test_dynamic_load.py`, `test_dynamic_slip.py`, `test_dynamic_terrain.py`, `test_dynamic_safety.py`, `test_dynamic_loops.py` (cases in `dynamic_cases.py`), `test_pid_options.py`, `test_park_reset.py` (a retreat ends at an e-stop), `test_guard_values.py` |
| `rover_drive_control` | unit, tuner and gains | same folder | `test_tuning.py`, `test_real_drive_gains.py` (the real rover's steering override and its 5 deg deadzone) |
| `rover_drive_control` | ros2 | `src/tests/ros2/controls/mobility/rover_drive_control` | nodes with fake neighbours, node processes, stale inputs, silent command, mode service, steer rate and state, health node, contract and parameters |
| `rover_drive_control` | ros2, dynamic mode and tuner | same folder | `test_dynamic_mode.py` (`control_mode`, `gain_changes`, the dynamic inputs and reports), `test_autotune_node.py` (its file, its refusals, a whole run on the mock) |
| `rover_msgs` | unit | `src/tests/unit/interfaces/rover_msgs` | `test_dynamic_messages.py`: the five messages of the dynamic mode and the tuner, with the other message tests |
| `rover_drive_kinematics` | unit | `src/tests/unit/controls/mobility/rover_drive_kinematics` | `test_swerve.py` modes and limits, `test_parts.py` angles, geometry, body fit |
| `rover_drive_joints` | unit | `src/tests/unit/controls/mobility/rover_drive_joints` | feedback codecs |
| `rover_drive_adapter_kit` | unit, ros2 | `src/tests/{unit,ros2}/controls/mobility/rover_drive_adapter_kit` | duty shaping, joint mapping, feedback ingest, duty settings of a node |
| `rover_safety` | unit, ros2 | `src/tests/{unit,ros2}/controls/safety/rover_safety` | latch, launch file, single owner of the topic, node with fake neighbours |
| `rover_motor_model` | unit | `src/tests/unit/simulation/rover_motor_model` | motor and joint plant |
| `rover_bringup` | ros2 | `src/tests/ros2/bringup/rover_bringup` | `test_mobility_launch.py`, `test_mobility_settings.py`, interface graph, parameter files |
| `rover_configs` | unit, ros2 | `src/tests/unit/config/rover_configs/test_mobility_files.py`, `test_speed_limit_readers.py`, `src/tests/ros2/config/rover_configs/test_mobility_limits.py` | the files of `configs/mobility`; `test_speed_limit_readers.py` pins `max_speed` 0.6 m/s, its relation to the motor data and the readers |
| whole stack on the mock | system | `src/tests/ros2/system/mobility` | start, data flow and rates, frames, wiring, stop (`expectations.yaml` lists nodes, topics, QoS and rates) |

```bash
python3 src/tests/tools/run/run_layer.py system     # the system checks
```

## Offline batches

`src/tests/tools/drive_harness/` runs the guard and the tuner on random plants with the workspace sourced and no ROS graph.
`guard_batch.py` counts false and missed alarms of the safety guard (it passes with 0 false alarms and a detection of 95 percent or
more). `tuner_batch.py` lets the tuner decide on random plants and judges every accepted gain set on the true plant (it passes with
0 unsafe and 0 unstable accepts). `src/tests/tools/tests/test_drive_harness.py` tests the harness.

```bash
python3 src/tests/tools/drive_harness/guard_batch.py --n 400 --tp 100
python3 src/tests/tools/drive_harness/tuner_batch.py --n 100
```

## Checks of a running stack

| Tool | Does |
|---|---|
| `src/tests/tools/live/live_check.py <target>` | compares the graph, QoS, rates and TF of a running stack with `live_stack.yaml`; `--drive` drives it through `joy` |
| `src/tests/tools/param_dump/param_dump.py` | dumps the parameters of each drive node per target and compares two dumps |

## Repository rules that touch mobility

| Rule | Checks |
|---|---|
| `dep_lint` | each package imports only what its `package.xml` lists, and groups follow the layering |
| `contract_check` | each `contract.yaml` names its package, a status, and relative topics with a type |
| `wiring_check` | a topic has one type in every contract, and a subscribed topic has a publisher or a stated source |
| `interface_check` | topic and service names in contracts and in `configs/mobility/names.yaml` have the type of `src/tests/ros2/system/interfaces.yaml` |
| `test_check` | every package has a suite, and every launch and config file has a test that names it |

## Charts

```bash
python3 .claude/skills/write/skills/flowchart/scripts/draw.py docs/mobility/diagrams/*.flow.yaml
python3 .claude/skills/write/skills/flowchart/scripts/draw.py --check
```

The first command redraws each `.svg` from its `.flow.yaml`, the second fails when an `.svg` differs from its source.
