# Test report: cameras and radio link

## What was tested

| Item | Value |
|---|---|
| Branch | `camera-and-comms` |
| Base | `main` at `6d7b743` |
| Code | tree of `58eef9c` |
| Machine | one x86_64 laptop, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, no Docker image |
| Date | 2026-12-12 |

## Change areas

| Area | Verified by |
|---|---|
| `rover_cameras` | unit, ROS and launch tests with fake cameras and a fake servo board |
| `rover_camera_viewer` | key tests, ROS tests with a fake window and rover, launch test |
| `rover_comms` | unit and ROS tests, and two real `zenoh-bridge-ros2dds` on loopback |
| `rover_msgs`, `rover_node_kit` | message and codec tests |
| repository rules | `rover check`: passed |

## Results

| Stage | Tests | Passed | Failed | Skipped | Time (s) |
|---|---|---|---|---|---|
| unit | 1346 | 1345 | 0 | 1 | 55 |
| ros | 154 | 148 | 6 | 0 | 224 |
| rostest | 30 | 10 | 11 | 9 | 382 |

Skipped: one expected failure of `rover_msgs`, and the 9 `can_hardware` system tests (no `vcan0`).

### Packages the branch adds or changes

| Package | Stage | Tests | Passed | Failed |
|---|---|---|---|---|
| rover_camera_viewer | ros | 4 | 4 | 0 |
| rover_camera_viewer | rostest | 1 | 1 | 0 |
| rover_camera_viewer | unit | 6 | 6 | 0 |
| rover_cameras | ros | 14 | 14 | 0 |
| rover_cameras | rostest | 1 | 1 | 0 |
| rover_cameras | unit | 49 | 49 | 0 |
| rover_comms | ros | 26 | 26 | 0 |
| rover_comms | rostest | 2 | 2 | 0 |
| rover_comms | unit | 110 | 110 | 0 |
| rover_msgs | ros | 5 | 5 | 0 |
| rover_msgs | unit | 25 | 24 | 0 |
| rover_node_kit | ros | 11 | 11 | 0 |
| rover_node_kit | unit | 68 | 68 | 0 |

## Coverage

91% of 718 statements in the changed Python modules that this run recorded. Lowest: `render_cyclone.py` 60%,
`site_config.py` 83%, `render_bridge.py` 85%, mostly their command line entry points.

The node modules are left out of that figure: the ROS tests run them, but this local `--symlink-install` build did
not record them. `rover test coverage` was not completed. CI computes the gate.

## Failures

| Package | Stage | Failed | Cause | From this change |
|---|---|---|---|---|
| rover_bringup | rostest | 10 | the `twist_mux` package is not installed on the machine | no, the branch leaves it unchanged |
| rover_nav2 | ros | 6 | `controller_server` exits: installed `nav2_msgs` and `fastcdr` do not match (`undefined symbol`) | no, the branch leaves it unchanged |
| rover_nav2 | rostest | 1 | `controller_server` exits: installed `nav2_msgs` and `fastcdr` do not match (`undefined symbol`) | no, the branch leaves it unchanged |

These have not been run on `main` on this machine.

## Not run

| Item | Why |
|---|---|
| ROS and launch tests of `rover_actuators`, `rover_arm_control`, `rover_can`, `rover_configs`, `rover_drive_adapter_kit`, `rover_drive_control`, `rover_fakes`, `rover_gazebo`, `rover_joy`, `rover_safety`, `rover_sensors`, `rover_teleop`, `rover_unity` | the full run was stopped for time; the branch changes none of these packages, though they build against the changed `rover_msgs` and `rover_node_kit` |
| system suite `mobility` | stopped part way, with failures; it needs `twist_mux` |
| system suite `can_hardware` | all 9 tests skipped, no `vcan0` |
| simulator tests | the branch changes no simulated part |
| hardware | no cameras, servo boards, Jetson or radios here |

## Reproduce

```bash
export PYTHONNOUSERSITE=1   # if a newer NumPy is installed for the user
rover build
rover test unit --cov
rover test ros2 --cov
rover test coverage
rover check
```
