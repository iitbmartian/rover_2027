# Test report: cameras in the dashboard

## What was tested

| Item | Value |
|---|---|
| Branch | `dash-cameras` |
| Based on | `dashboard` at `5eff79b` with `camera-and-comms` merged |
| Code | tree of `d230ad2` |
| Machine | one x86_64 laptop, Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, Node.js 24, no Docker image |
| Date | 2026-12-12 |

## Results

| Check | Result |
|---|---|
| `npm test` and `npm run build` of `rover_dashboard` | 29 passed, builds |
| unit, whole repository | 1395 passed, 2 failed, 1 expected failure |
| C++ unit tests | 207 run, 3 skipped, 0 problems |
| `src/tests/tools/tests` | 567 passed |
| ROS and launch tests of `rover_cameras` | 15 passed |
| ROS and launch tests of `rover_comms`, with two real `zenoh-bridge-ros2dds` | 28 passed |
| ROS tests of `rover_msgs` | 6 passed |
| `rover check` | `test_check` reports 7 problems, the other checks pass |

## End to end

Headless Chrome on the dashboard, `start.sh`, `camera_tiler`, `camera_servo` and `brake` as built, with test
pictures and three stand-in servo boards on loopback:

- the grid appears; a click enlarges that camera; a click on the large view returns to the grid
- two arrow keys and one button each moved the board by 2 degrees; arrows do nothing in the grid
- with the brake on a jog is refused and logged, after the release it moves again
- the bridge offers the three camera services only, and rejects a publish from the browser
- the same session behind two radio bridges: three servo moves arrived at the rover side

## Failures

| Where | Failed | From this change |
|---|---|---|
| unit, `rover_actuators` `test_shared_values.py` | 2 (`KeyError` on `motors`, `node_id`) | no: the same on `dashboard` alone |
| `test_check`: 7 firmware folders without `board.yaml` | 7 | no: the same on `dashboard` alone |

## Not run

| Item | Why |
|---|---|
| ROS and launch tests of the other packages, system and simulator tests | the change does not touch them |
| hardware | no cameras, servo boards, Jetson or radios here |
