# Port plan: cameras and radio link

Status: proposed

The code was written with this plan, before an approval. Approval of the pull request is approval of the plan; an
item the reviewer rejects is changed on the branch.

## Summary

Two existing packages come into the repository: the multi camera package (RTSP cameras on LuckFox boards with pan
and tilt servos, and an operator window) and the radio link package. Main problems of the old code: one dead camera
froze the whole picture, servo moves could brown out a board, and the camera picture did not cross the link.

## Before and after

Before: `luckfox_multicam` (5 nodes), `luckfox_multicam_interfaces`, and a `rover_comms` that no branch of `main`
had. After:

```
hardware/cameras/rover_cameras    camera_driver (per camera), camera_tiler, camera_servo
base station dashboard             shows the picture, not part of this port
hardware/comms/rover_comms        link_heartbeat, bridge_supervisor, link_probe, link_echo
interfaces/rover_msgs             LinkProbe, LinkStats, SelectCameraMode, JogCameraServo
```

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | the operator window is not ported; the dashboard uses the topics, service and action | one dashboard shows the cameras beside its other work | cameras are unseen at the base until the dashboard has them | `test_bridge_pair.py` |
| S2 | messages move to `rover_msgs`; the interface package goes | one message package | a shared area changes | `message_check`, message tests |
| S3 | logic in plain classes, thin nodes, feature folders | repo rules | none | unit tests |
| S4 | every value in YAML, no defaults in code | repo rules | a missing value stops a node | parameter file tests |
| S5 | JPEG code in one module of `rover_cameras` | driver and tiler share it | none | `test_jpeg.py` |
| S6 | `contract.yaml` per package, relative names | repo rules | none | contract tests |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | the tiler keeps the latest frame per camera and publishes on a timer | one dead camera froze the picture | none | `test_one_camera_stopping_leaves_the_others_live` |
| C2 | clicks use one layout for drawing and picking | one camera shown large rejected clicks | none | `test_tile.py` |
| C3 | one thread owns a capture and releases it | release during a read, leaked captures | a hung read keeps a thread; at most 3 | `test_capture.py` |
| C4 | the driver retries at start | it exited when the camera was off | none | `test_capture.py`, `test_nodes.py` |
| C5 | a lock per board, never waiting | one slow board stopped all servos | a second jog is refused, not queued | `test_servo.py` |
| C6 | a failed camera is on `diagnostics` | it was only logged | none | `test_nodes.py` |
| C7 | one frame in the GStreamer sink | delay could grow without bound | none | `test_pipeline.py` |
| C8 | `link.yaml` names follow the contracts | teleop over the link could not work | none | `test_link_names.py` |
| C9 | the installer allows the bridge restart with sudo | the supervisor had no permission | a sudoers file for one command | `test_render_bridge.py`; hardware |

### Behavior

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | a camera without new frames shows NO SIGNAL | a frozen picture looked live | none | `test_tile.py` |
| B2 | every servo move is at most 5 degrees and starts from the queried angle | brownouts | boards on the old server cannot be jogged | `test_servo.py`; hardware |
| B3 | jog angles are in radians, on `cameras/joint_states` too | ROS convention | none | `test_nodes.py` |
| B4 | the camera picture, names, mode, click and jog cross the link, on a third lane | the base station had no camera | bandwidth on the radio | `test_bridge_pair.py`; hardware |
| B5 | a jog can be cancelled | the operator could not stop a long jog | none | `test_servo.py`, `test_nodes.py` |
| B6 | the link uses mutual TLS unless a site file turns it off | ports on the rover had no authentication | a gateway needs keys before it starts | `test_render_bridge.py`, `test_bridge_pair.py`; hardware |
| B7 | probe echoes keep the supervisor from restarting the bridge, as heartbeats do | a healthy bridge was restarted every minute without `link_heartbeat` | none | `test_link_nodes.py` |
| B8 | probes are timed by the steady clock | a paused simulator looked like a lost link | none | `test_link_nodes.py` |
| B9 | the rover gateway is the NUC | the team's choice | the bridge shares a computer with navigation | `test_site_config.py`; hardware |
| B10 | the brake and `safety/brake_request` cross the link | the base station's stop did not reach the rover | none | `test_link_names.py`; hardware |
| B11 | the supervisor pings the base gateway, not the base router | a healthy bridge was restarted every minute while the gateway PC was off | a stuck bridge is restarted only while that PC answers | `test_site_config.py`; hardware |

## Removed

| What | It did |
|---|---|
| `viewer_node` | the operator window: the picture, mouse clicks and arrow keys; the dashboard takes this over |
| `ground_station_node` | a second window showing the raw streams without the tiler |
| camera probing in the launch file | started drivers only for cameras that answered; drivers now retry instead |
| `crop_tile`, `tile_bbox` | unused functions |
| "assume the servo is at 90 degrees" | moved a servo blind on a board that could not tell its angle |
| `center_servos`, centring on quit | moved every servo to the middle (only in an unpublished copy) |

## Stays the same

The picture layout, click behaviour, the board protocol, the link's sites, domains, lanes for control and
telemetry, the installer's steps apart from the keys.

## Not doing

The drivers stay in Python (`rclpy`): GStreamer is used through OpenCV, and no node is a managed lifecycle node.

## Questions

| Question | Recommendation |
|---|---|
| Is Python accepted for a hardware driver? | yes, record the exception |
| Where does the servo server of the boards live? | it stays with the provisioning tools; the protocol is in the README |

## Result

S1 to S6, C1 to C9 and B1 to B11 are done; the test named in each row passes. Untested on hardware: the Jetson
decoder, real camera streams, servo motion, the sudoers rule on the gateway, and the
radio with the camera picture on it. See the [test report](../test-reports/2026-12-12-cameras-and-comms.md).
