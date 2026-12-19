# Test report: radio link

## What was tested

| Item | Value |
|---|---|
| Branch | `radio-link`, on top of `cameras` |
| Base | `main` at `99d95b4` |
| Code | tree `5914fbf`, commit `cc21a8f` |
| Machine | one x86_64 laptop, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, no Docker image |
| Date | 2026-12-14 |

## Change areas

| Area | Verified by |
|---|---|
| `rover_comms` | unit and ROS tests, and two real `zenoh-bridge-ros2dds` on loopback over TLS: the camera topics, service and action are checked at the base |
| `rover_msgs`: `LinkProbe`, `LinkStats` | message tests, and the link node tests that use them |
| `configs/comms/`, `rover_configs` | the comms tests, one of which runs the installed installer up to its host check |
| zenoh bridge install in setup and CI | tool tests |
| repository rules | `rover test lint` |

## Results

| Stage | Scope | Tests | Passed | Failed | Skipped |
|---|---|---|---|---|---|
| lint | repository | | pass | 0 | |
| unit | all packages | 1417 | 1416 | 0 | 1 |
| C++ unit | all packages | 222 | 219 | 0 | 3 |
| ros | `rover_comms` | 21 | 21 | 0 | 0 |
| rostest | `rover_comms` | 3 | 3 | 0 | 0 |
| ros | `rover_cameras` | 15 | 15 | 0 | 0 |
| rostest | `rover_cameras` | 3 | 3 | 0 | 0 |
| ros | `rover_msgs` | 6 | 6 | 0 | 0 |
| tool tests | `src/tests/tools/tests` | 580 | 580 | 0 | 0 |

The skipped unit test is an expected failure of `rover_msgs`.

## Coverage

94.4% of the 1073 statements changed since `main` ran, those of `cameras` included
(`rover test coverage rover_comms rover_cameras`).

## Not run

| Item | Why |
|---|---|
| ROS and launch tests of the other packages | the branch changes none of them; CI runs them |
| system suites `mobility` and `can_hardware` | this machine has neither `twist_mux` nor `vcan0`; CI runs them |
| CI image build with the zenoh bridge | no Docker here; CI builds it |
| simulator tests | the branch changes no simulated part |
| installer on a gateway, radios | no gateway or radios here |

## Reproduce

```bash
export PYTHONNOUSERSITE=1   # if a newer NumPy is installed for the user
rover build
rover test lint
rover test unit
rover test coverage rover_comms rover_cameras
python3 -m pytest src/tests/ros2/interfaces/rover_msgs
python3 -m pytest src/tests/tools/tests
```
