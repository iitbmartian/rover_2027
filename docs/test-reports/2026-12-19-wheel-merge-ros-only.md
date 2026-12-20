# Wheel sensor work merged with main (ros-only)

> Written before the wheel code moved to `rover_joints`: `wheel_boards` and the wheel sensor files named here are now `wheel_joints` and `configs/joints/mobility/`. The test counts are of that commit.

## What was tested

Commit 4e4ebca5, tree 80b595a6, 2026-12-19, a laptop with Ubuntu 24.04 and ROS 2 Jazzy, outside the team's Docker image: a colcon
symlink install and pytest, so `rover test` itself did not run.

## Results

| Suite | Result |
|---|---|
| ROS suites outside `hardware/can_bus` and `firmware` | passed |
| ROS `rover_can_bus`, `rover_can_boards` | passed, the tests that need `vcan0` skipped |
| ROS wheel board | not there: its tests come with the firmware |
| unit config | 314 passed, 21 failed: every one in `test_wheel_board_headers.py`, which needs the new firmware |
| unit, other folders | passed, `simulation` run one package at a time |
| unit repository tools | 873 passed, 6 failed, 1 error |
| pre-commit, all files | passed |

## Failures

`test_message_check.py` (3), `test_params_live.py` and the collection error of `lint/test_check.py` are in code these
changes do not touch.

## Not run

The panel tests (Textual is not installed), `rover test sim`, the CAN tests that need `vcan0`, and anything on a real
board or motor.
