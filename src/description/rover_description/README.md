# rover_description

The rover model and the numbers every group reads about it: shape, kinematics, limits and motors. It is in the
`description` group, so simulation, controls, autonomy and bringup all depend on it. Its one node is
`robot_state_publisher`, started by `description.launch.py` with the model.

| Path | Content |
|---|---|
| `urdf/rover.urdf.xacro` | the model, with its arguments described at the top; `rover_body`, `rover_gazebo`, `rover_ros2_control` and `rover_sensors` `.xacro` are included |
| `meshes/` | STL files, in Git LFS |
| `launch/description.launch.py` | `robot_state_publisher` with the model |
| `config/rover_kinematics.yaml` | wheel and rocker geometry derived from the CAD |
| `config/rover_limits.yaml` | speeds, yaw and spin rates, turn radius and steering range; the one home of the limits, a target's file may only lower them |
| `config/rover_motors.yaml` | motors, gearboxes and encoders, the one home of the motor numbers |
| `config/rover_footprint.yaml` | the space the rover takes up, for navigation and mapping |
| `rviz/rover.rviz` | the model in RViz |
| `tools/` | `derive_ratios.py` and `generate_description.py`, which need the CAD export (`--urdf`) |

## Run

```bash
rover build rover_description
xacro install/rover_description/share/rover_description/urdf/rover.urdf.xacro
ros2 launch rover_description description.launch.py                       # robot_state_publisher
ros2 launch rover_description description.launch.py use_sim_time:=true    # on /clock
```

Launch arguments: `use_sim_time` (`false`) and `names`, a YAML file `names: {name in the code: name to use}`.
`robot_description` and the fixed frames of the model go out under `base_footprint`. The moving joints come from
`joint_states`: `model_joints` of `rover_drive_control` or the simulator's controllers. Gazebo has its model spawned by
`rover_bringup` `sim.launch.py`, which starts its own publisher.

`controllers_file` has no default. The launch file that starts a simulator passes the controller settings.
Mesh paths are absolute `file://` URIs, because the model is spawned from a string and `package://` would not
resolve there.

## Test

```bash
rover test rover_description
```

Suites: `src/tests/unit/description/rover_description` (model, launch file) and
`src/tests/ros2/description/rover_description` (limits). Frame names are checked against `src/tests/ros2/frames.yaml`.
