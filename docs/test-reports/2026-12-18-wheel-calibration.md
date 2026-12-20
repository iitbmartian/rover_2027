# Wheel calibration and single motor runs (#170, #171)

> Written before the wheel code moved to `rover_joints`: the tool and services named here (`rover calibrate wheel`, `mobility/run_motor`, `mobility/calibrate`, `rover_drive_calibration`) are now `rover calibrate sensors` and `rover calibrate filter` (windows of `rover_joints`) and the Bench action `bench/run`. The test counts are of that commit.

## What was tested

Commit 2bb59398, tree 34d46d9a, 2026-12-18, a laptop with Ubuntu 24.04 and ROS 2 Jazzy. Run outside the team's Docker image, with
a colcon symlink install and pytest, so `rover test` itself did not run.

## Change areas

| Area | Verified by |
|---|---|
| calibration, agreement check, fits, run gate, record (`rover_drive_control`) | unit tests |
| services `mobility/run_motor` and `mobility/calibrate`, the calibration tool | ROS tests on a fake board |
| wheel board firmware, protocol 3 | host tests of the board logic, `arm-none-eabi-gcc` builds, `cppcheck` |
| `configs/`, `rover_msgs`, `rover_bringup`, `tools` (shared) | unit and ROS tests, repository rules |

## Results

| Suite | Result |
|---|---|
| unit `rover_drive_control` | 405 passed |
| unit `rover_bringup` | 87 passed |
| unit config | 336 passed |
| unit repository tools | 641 passed, 3 failed, 1 error |
| ROS `rover_drive_control` | 161 passed |
| ROS `rover_drive_adapter_kit` | 49 passed |
| ROS `rover_fakes` | 27 passed |
| ROS `rover_gazebo` | 53 passed |
| ROS `rover_unity` | 32 passed, 3 deselected |
| ROS `rover_bringup` (parameter files, interface graph) | 27 passed, 3 deselected |
| ROS wheel board | 47 passed, 5 skipped |
| firmware build, four wheels | built |
| pre-commit, all files | passed |

Coverage was not measured.

## Failures

The three failures are in `test_message_check.py` and also happen without this change. The error is pytest collecting
`test_files` of `lint/test_check.py`, which is a script and no test.

## Not run

| Item | Why |
|---|---|
| wheel board talk tests (5) | the laptop has no `vcan0`; CI runs them |
| `rover test sim`, C++ suites of this tree | need Docker or a full build; the disk is nearly full. No C++ changed here |
| any real board or motor | a person flashes and powers hardware |

## Reproduce

```bash
rover build
rover test unit rover_drive_control rover_bringup rover_configs
rover test ros2 rover_drive_control rover_drive_adapter_kit rover_fakes rover_gazebo rover_unity rover_bringup
```
