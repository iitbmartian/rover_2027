# Port plan: cameras

Status: proposed

The code was written with this plan, before an approval. Approval of the pull request is approval of the plan; an
item the reviewer rejects is changed on the branch.

## Summary

The multi camera package comes into the repository: RTSP cameras on LuckFox boards with pan and tilt servos. Main
problems of the old code: one dead camera froze the whole picture, and servo moves could brown out a board. The radio
link that carries the picture to the base station is a [separate change](../../src/hardware/comms/README.md).

## Before and after

Before: `luckfox_multicam` (5 nodes) and `luckfox_multicam_interfaces`. After:

```
hardware/cameras/rover_cameras    camera_driver (per camera), camera_tiler, camera_servo
camera_viewer                      a window with the picture, clicks and keys; off unless gui:=true
interfaces/rover_msgs             SelectCameraMode, JogCameraServo
configs/cameras                   cameras.yaml
```

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | the operator window comes back as `camera_viewer`, a node of its own that is off unless `gui:=true` of `cameras.launch.py` or `camera_viewer.launch.py` starts it; the dashboard can still use the topics, service and action | the review asked for the viewer in this change; the Jetson has no screen | needs a display; without one it stops and the cameras go on | `test_view.py`, `test_nodes.py`, `test_launch.py` |
| S2 | messages move to `rover_msgs`; the interface package goes | one message package | a shared area changes | `message_check` |
| S3 | logic in plain classes, thin nodes, feature folders | repo rules | none | unit tests |
| S4 | every value in YAML, no defaults in code | repo rules | a missing value stops a node | parameter file tests |
| S5 | JPEG code in one module of `rover_cameras` | driver and tiler share it | none | `test_jpeg.py` |
| S6 | `contract.yaml`, relative names | repo rules | none | contract tests |
| S7 | the parameters are in `configs/cameras/`, read through `rover_configs` | one place for the values a person tunes | a shared area changes | `test_nodes.py`, `test_launch.py` |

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

### Behavior

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | a camera without new frames shows NO SIGNAL | a frozen picture looked live | none | `test_tile.py` |
| B2 | every servo move is at most 5 degrees and starts from the queried angle | brownouts | boards on the old server cannot be jogged | `test_servo.py`; hardware |
| B3 | jog angles are in radians, on `cameras/joint_states` too | ROS convention | none | `test_nodes.py` |
| B4 | a jog can be cancelled | the operator could not stop a long jog | none | `test_servo.py`, `test_nodes.py` |
| B5 | `hw_decode:=true\|false` of the launch sets the decoder of every camera; a change while running is refused | the Jetson needs it without editing a file; a change was accepted and did nothing | none | `test_launch.py`, `test_nodes.py`; hardware |

## Removed

| What | It did |
|---|---|
| `viewer_node` | the operator window, now `camera_viewer`: it no longer needs the camera list from a launch file, and it does not centre the servos on quit |
| `ground_station_node` | a second window showing the raw streams without the tiler |
| camera probing in the launch file | started drivers only for cameras that answered; drivers now retry instead |
| `crop_tile`, `tile_bbox` | unused functions |
| "assume the servo is at 90 degrees" | moved a servo blind on a board that could not tell its angle |
| `center_servos`, centring on quit | moved every servo to the middle (only in an unpublished copy) |

## Stays the same

The picture layout, click behaviour, the keys of the window (arrows, digits 1 to 9, q or Esc) and the board
protocol.

## Not doing

The drivers stay in Python (`rclpy`): GStreamer is used through OpenCV, and no node is a managed lifecycle node.

## Questions

| Question | Recommendation |
|---|---|
| Is Python accepted for a hardware driver? | yes, record the exception |
| Where does the servo server of the boards live? | it stays with the provisioning tools; the protocol is in the README |

## Result

S1 to S7, C1 to C7 and B1 to B5 are done; the test named in each row passes. Untested on hardware: the Jetson
decoder, real camera streams and servo motion.

See the [test report](../test-reports/2026-12-14-cameras.md).
