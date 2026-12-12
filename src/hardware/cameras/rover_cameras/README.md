# rover_cameras

The cameras of the rover. Each camera is a LuckFox Pico Plus board on the rover network that streams H.265 or H.264
over RTSP and turns a pan and a tilt servo. This package runs on the Jetson. The window at the base station is
[rover_camera_viewer](../../../station/rover_camera_viewer/README.md).

```
 camera board 1 --RTSP--> camera_driver_cam1 --cameras/cam1/compressed--\
 camera board 2 --RTSP--> camera_driver_cam2 --cameras/cam2/compressed---> camera_tiler --cameras/tiled/compressed--> viewer
   ...                                                                        ^  cameras/tiled/names, mode
                                                                              +--- cameras/select_mode <-- click
 camera board n <--TCP 9000-- camera_servo <-- cameras/jog_servo <-- arrow key
                              camera_servo --cameras/joint_states-->
                              camera_servo <-- safety/estop
```

Only the composited picture crosses the radio (`rover_comms` `config/link.yaml`), so the bandwidth does not grow
with the number of cameras.

## Run

```bash
ros2 launch rover_cameras cameras.launch.py params:=/path/cameras_local.yaml
```

`config/cameras.yaml` has placeholder addresses (the repository is public). Put the real ones in a local file that
repeats only what differs:

```yaml
/**:
  ros__parameters:
    camera_names: [cam1, cam2, cam3]
    cameras:
      cam1: {address: <board 1>}
      cam2: {address: <board 2>, codec: h264}
      cam3: {address: <board 3>}
    hw_decode: true   # Jetson only
```

## Nodes

| Node | Does |
|---|---|
| `camera_driver` (one per camera) | opens the RTSP stream with GStreamer and publishes JPEG frames. A camera that is down at start, stops, or hangs is opened again; its state is on `diagnostics` |
| `camera_tiler` | one picture of all cameras. A camera with no frame for `stale_after` shows NO SIGNAL. Serves the clicks: a tile opens it large with the others as thumbnails, the large view goes back |
| `camera_servo` | jogs pan and tilt. Refuses while the e-stop is engaged or unknown, and while the same board is still moving |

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
| stream address, codec, decoder | `capture/pipeline.py`, `config/cameras.yaml` |
| reconnect behaviour | `capture/worker.py`, `capture/stream_keeper.py` |
| picture layout and clicks | `tile/layout.py`, `tile/compose.py` |
| servo protocol and safety rules | `servo/board.py`, `servo/rig.py` |

## Test

```bash
rover build rover_cameras && rover test rover_cameras
```

Fake cameras and a fake servo board stand in for the hardware. **Only hardware can show**: the Jetson decoder
(`hw_decode`), the real streams and how the servos move.
