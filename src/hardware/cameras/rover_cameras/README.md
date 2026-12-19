# rover_cameras

The cameras of the rover. Each camera is a LuckFox Pico Plus board on the rover network that streams H.265 or H.264
over RTSP and turns a pan and a tilt servo. This package runs on the Jetson. Showing the picture and taking the
operator's clicks and keys is the job of the base station dashboard, which is not part of this package: see
[For the dashboard](#for-the-dashboard).

```
 camera board 1 --RTSP--> camera_driver_cam1 --cameras/cam1/compressed--\
 camera board 2 --RTSP--> camera_driver_cam2 --cameras/cam2/compressed---> camera_tiler --cameras/tiled/compressed--> dashboard
   ...                                                                        ^  cameras/tiled/names, mode
                                                                              +--- cameras/select_mode <-- dashboard
 camera board n <--TCP 9000-- camera_servo <-- cameras/jog_servo <-- dashboard
                              camera_servo --cameras/joint_states-->
```

Only the composited picture crosses the radio (`rover_comms`, `configs/comms/link.yaml`), so the bandwidth does not
grow with the number of cameras.

## Run

```bash
ros2 launch rover_cameras cameras.launch.py params:=/path/cameras_local.yaml hw_decode:=true   # on the Jetson
```

`configs/cameras/cameras.yaml`, at the repository root, has placeholder addresses (the repository is public). Put the real ones in a local file that
repeats only what differs:

```yaml
/**:
  ros__parameters:
    camera_names: [cam1, cam2, cam3]
    cameras:
      cam1: {address: <board 1>}
      cam2: {address: <board 2>, codec: h264}
      cam3: {address: <board 3>}
```

`hw_decode` is a parameter of each `camera_driver`: `true` decodes on the Jetson (`nvv4l2decoder`), `false` in
software. The launch argument `hw_decode:=true|false` sets it for every camera and beats the files. It is read at
start, so changing it while a driver runs is refused.

## For the dashboard

The dashboard runs at the base station (domain 43). The bridges bring it these, under the same names and types as on
the rover; `test_bridge_pair.py` checks each one.

| Name | Kind and type | What to know |
|---|---|---|
| `cameras/tiled/compressed` | topic, `sensor_msgs/CompressedImage` (JPEG) | the one picture of all cameras, up to 10 a second. Reliable or best effort subscribers both get it |
| `cameras/tiled/names` | topic, `std_msgs/String`, latched | camera names, comma separated. Subscribe reliable, transient local |
| `cameras/tiled/mode` | topic, `std_msgs/Int32`, latched | 0 grid, N the Nth name shown large. Subscribe reliable, transient local |
| `cameras/joint_states` | topic, `sensor_msgs/JointState` | `<name>_pan` and `<name>_tilt` in rad. Sent when a servo moves, so it is empty until then |
| `cameras/select_mode` | service, `rover_msgs/SelectCameraMode` | a click: `x_norm`, `y_norm` as fractions 0 to 1 of the picture. A tile opens large, the large view goes back |
| `cameras/jog_servo` | action, `rover_msgs/JogCameraServo` | `camera`, `servo` (1 pan, 2 tilt), `delta` in rad. 0.035 rad (2 degrees) per key press works well. Cancelling stops after the step in hand, and the result gives the angle reached |

A frozen picture looks live, so say when no frame came for about a second. The raw streams
(`cameras/<name>/compressed`) and `diagnostics` stay on the rover; a failed camera shows as NO SIGNAL in the picture.

## Nodes

| Node | Does |
|---|---|
| `camera_driver` (one per camera) | opens the RTSP stream with GStreamer and publishes JPEG frames. A camera that is down at start, stops, or hangs is opened again; its state is on `diagnostics` |
| `camera_tiler` | one picture of all cameras. A camera with no frame for `stale_after` shows NO SIGNAL. Serves the clicks: a tile opens it large with the others as thumbnails, the large view goes back |
| `camera_servo` | jogs pan and tilt. Refuses a jog while the same board is still moving |

Topics, services and actions are in [contract.yaml](contract.yaml).

## The servos

A large step draws enough current to brown out the board, so the rule is: **no command moves a servo more than 5
degrees**. `camera_servo` asks the board where the servo is before every jog and walks to the target in steps of
`max_step_deg` (at most 5, a larger value stops the node) with `step_delay` between them. A board that cannot tell
its angle is not moved.

The board's server (from the camera provisioning tools, not part of this repository) speaks one line per TCP
connection:

| Request | Answer |
|---|---|
| `<servo>,<angle>\n` (servo 1 pan, 2 tilt; angle 0 to 180) | `OK` |
| `<servo>,?\n` | `OK <angle>` |

A board running the old server answers the query with an error. Update it before jogging.

## When NumPy breaks OpenCV

A newer NumPy installed with `pip --user` shadows the system one that `cv2` was built against, and the node stops at
`import cv2`. The launch files set `PYTHONNOUSERSITE=1`; with `ros2 run`, export it yourself.

## Where things are

| Change | File |
|---|---|
| stream address, codec, decoder | `capture/pipeline.py`, `configs/cameras/cameras.yaml` |
| reconnect behaviour | `capture/worker.py`, `capture/stream_keeper.py` |
| picture layout and clicks | `tile/layout.py`, `tile/compose.py` |
| servo protocol and safety rules | `servo/board.py`, `servo/rig.py` |

## Test

```bash
rover build rover_cameras && rover test rover_cameras
```

Fake cameras and a fake servo board stand in for the hardware. **Only hardware can show**: the Jetson decoder
(`hw_decode`), the real streams and how the servos move.
