# Test report: cameras and radio link

## What was tested

| Item | Value |
|---|---|
| Branch | `camera-and-comms` |
| Base | `main` at `6d7b743` |
| Code | tree of `7406922` |
| Machine | one x86_64 laptop, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, no Docker image |
| Date | 2026-12-12 |

## Change areas

| Area | Verified by |
|---|---|
| `rover_cameras` | unit, ROS and launch tests with fake cameras and a fake servo board |
| `rover_comms` | unit and ROS tests, and two real `zenoh-bridge-ros2dds` on loopback: the camera topics, service and action are checked at the base |
| `rover_msgs` | message tests |
| `src/tests/tools` | 510 tool tests |
| repository rules | `rover check`: passed |

## Results

| Stage | Tests | Passed | Failed | Skipped | Time (s) |
|---|---|---|---|---|---|
| unit | 1339 | 1338 | 0 | 1 | 55 |
| ros | 45 | 45 | 0 | 0 | 56 |
| rostest | 3 | 3 | 0 | 0 | 13 |

Unit is the whole repository. `ros` and `rostest` are the three packages below. Skipped: one expected failure of `rover_msgs`.

### Packages the branch adds or changes

| Package | Stage | Tests | Passed | Failed |
|---|---|---|---|---|
| rover_cameras | ros | 14 | 14 | 0 |
| rover_cameras | rostest | 1 | 1 | 0 |
| rover_cameras | unit | 54 | 54 | 0 |
| rover_comms | ros | 26 | 26 | 0 |
| rover_comms | rostest | 2 | 2 | 0 |
| rover_comms | unit | 110 | 110 | 0 |
| rover_msgs | ros | 5 | 5 | 0 |
| rover_msgs | unit | 25 | 24 | 0 |

## Coverage

94% of 1106 statements in `rover_cameras` and `rover_comms`. Lowest: `render_cyclone.py` 60%, `render_bridge.py`
85%, `site_config.py` 86%, mostly their command line entry points. `rover test coverage`, which runs everything
again, was not run. CI computes the gate.

## Failures

None.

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
