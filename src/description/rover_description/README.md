# rover_description

The rover model, shared by simulation, controls and autonomy.

| Path | Content |
|---|---|
| `urdf/rover.urdf.xacro` | the model, with its arguments described at the top |
| `meshes/` | STL files, in Git LFS |
| `config/rover_kinematics.yaml` | wheel and rocker geometry derived from the CAD |
| `tools/` | `derive_ratios.py` and `generate_description.py`, which need the CAD export (`--urdf`) |

## Run

```bash
rover build rover_description
xacro install/rover_description/share/rover_description/urdf/rover.urdf.xacro
ros2 launch rover_description description.launch.py   # robot_state_publisher with the model, use_sim_time:=true for /clock
```

`controllers_file` has no default. The launch file that starts a simulator passes the controller settings.
Mesh paths are absolute `file://` URIs, because the model is spawned from a string and `package://` would not
resolve there.
