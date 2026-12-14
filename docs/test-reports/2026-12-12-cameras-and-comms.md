# Test report: cameras and radio link

## What was tested

| Item | Value |
|---|---|
| Branch | `camera-and-comms` |
| Base | `main` at `6d7b743` |
| Code | tree of `0fe2779` |
| Machine | one x86_64 laptop, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, no Docker image |
| Date | 2026-12-14 |

## Change areas

| Area | Verified by |
|---|---|
| `rover_cameras` | unit, ROS and launch tests with fake cameras and a fake servo board |
| `rover_comms` | unit and ROS tests, and two real `zenoh-bridge-ros2dds` on loopback: the camera topics, service and action are checked at the base |
| `rover_msgs` | message tests |
| `src/tests/tools` | 510 tool tests |
| repository rules | `rover check`: all pass except `message_check`, which compares with a newer `main` that has `DriveStatus.msg` |

## Results

| Stage | Tests | Passed | Failed | Skipped | Time (s) |
|---|---|---|---|---|---|
| unit | 1337 | 1336 | 0 | 1 | 54 |
| ros | 37 | 37 | 0 | 0 | 46 |
| rostest | 26 | 4 | 13 | 9 | 407 |

Unit is the whole repository. `ros` and `rostest` are the three packages below and the two system suites. Skipped: one expected failure of `rover_msgs` in unit, and `can_hardware` without `vcan0`.

### Packages the branch adds or changes

| Package | Stage | Tests | Passed | Failed |
|---|---|---|---|---|
| rover_cameras | ros | 13 | 13 | 0 |
| rover_cameras | rostest | 1 | 1 | 0 |
| rover_cameras | unit | 53 | 53 | 0 |
| rover_comms | ros | 19 | 19 | 0 |
| rover_comms | rostest | 2 | 2 | 0 |
| rover_comms | unit | 109 | 109 | 0 |
| rover_msgs | ros | 5 | 5 | 0 |
| rover_msgs | unit | 25 | 24 | 0 |

## Coverage

94% of 999 statements in `rover_cameras` and `rover_comms`. Lowest: `render_cyclone.py` 62%, `render_bridge.py`
85%, `site_config.py` 85%, mostly their command line entry points. `rover test coverage`, which runs everything
again, was not run. CI computes the gate.

## Failures

| Package | Stage | Failed | Cause | From this change |
|---|---|---|---|---|
| system_mobility | rostest | 13 | the `twist_mux` package is not installed on the machine | no, the branch leaves it unchanged |

These have not been run on `main` on this machine.

## Not run

| Item | Why |
|---|---|
| ROS and launch tests of the other packages | the branch changes none of them; they build against the changed `rover_msgs` |
| system suite `mobility` | fails on this machine: `twist_mux` is not installed |
| system suite `can_hardware` | no `vcan0` |
| simulator tests | the branch changes no simulated part |
| hardware | no cameras, servo boards, Jetson or radios here |

## Reproduce

```bash
export PYTHONNOUSERSITE=1   # if a newer NumPy is installed for the user
rover build
rover test unit --cov
rover test ros2 rover_cameras rover_comms rover_msgs --cov
rover check
```
