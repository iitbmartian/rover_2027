# rover_camera_viewer

The camera window at the base station. It shows the picture of
[rover_cameras](../../hardware/cameras/rover_cameras/README.md) and sends clicks and key presses back.

```bash
ros2 launch rover_camera_viewer viewer.launch.py
```

| Input | Does |
|---|---|
| click a tile | that camera large, the others beside it |
| click the large view | back to all cameras |
| keys 1 to 9 | the arrows turn that camera (the view stays) |
| arrow keys | turn that camera by `jog_step` |
| q or Esc, or closing the window | quit |

The bar over the picture says which view is shown. It says **NO LINK: this picture is old** when no frame came for
`stale_after`, so a frozen picture is never taken for a live one.

Parameters are in `config/viewer.yaml`; the interfaces in [contract.yaml](contract.yaml). If the arrow keys do
nothing on another desktop, the log names the key code the window sent: set `arrow_left_code` and its three siblings.

## Test

```bash
rover build rover_camera_viewer && rover test rover_camera_viewer
```

A fake window stands in for the screen. The real arrow key codes can only be checked on the operator PC.
