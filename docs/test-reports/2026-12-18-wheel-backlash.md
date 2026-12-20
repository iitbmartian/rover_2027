# Gear backlash of the steering (#172)

> Written before the wheel code moved to `rover_joints`: the sensors and the estimation named here (`rover_drive_control`, `wheel_boards`) are now `wheel_joints` of `rover_joints`, and the backlash value is in `configs/joints/mobility/calibration/sensors.yaml`. The test counts are of that commit.

## What was tested

Commit afe04f92, tree 2ba57257, 2026-12-18, a laptop with Ubuntu 24.04 and ROS 2 Jazzy. Run outside the team's Docker image, with
a colcon symlink install and pytest, so `rover test` itself did not run. The suites ran just before the commit, and
and the unit tests of `rover_drive_control` and the repository tools ran again after the last small changes.

## Change areas

| Area | Verified by |
|---|---|
| backlash watch, steering filter, fit of the play | unit tests on a simulated gear train |
| calibration step `backlash` | unit tests of the dialogue, a ROS test on a fake board |
| `configs/`, `rover_msgs`, `tools` (shared) | unit and ROS tests, repository rules |

## Results

| Suite | Result |
|---|---|
| unit `rover_drive_control` | 415 passed |
| unit `rover_bringup` | 87 passed |
| unit config | 336 passed |
| unit repository tools | 641 passed, 3 failed, 1 error |
| ROS `rover_drive_control` | 162 passed |
| ROS `rover_drive_adapter_kit` | 49 passed |
| ROS `rover_fakes` | 27 passed |
| ROS `rover_gazebo` | 53 passed |
| ROS `rover_unity` | 32 passed, 3 deselected |
| ROS `rover_bringup` (parameter files, interface graph) | 27 passed, 3 deselected |
| ROS wheel board | 47 passed, 5 skipped |
| pre-commit, all files | passed |

Coverage was not measured.

## Failures

The three failures are in `test_message_check.py` and also happen without this change. The error is pytest collecting
`test_files` of `lint/test_check.py`, which is a script and no test.

## Not run

| Item | Why |
|---|---|
| wheel board talk tests (5) | the laptop has no `vcan0` |
| `rover test sim` | needs Docker |
| any real gear train | the play has not been measured, and which side each sensor sits on is unconfirmed |
