# rover_description

The rover model and the numbers every group reads about it: shape, kinematics, footprint and motors. It is in the
`description` group, so simulation, controls, autonomy and bringup all depend on it. Its one node is
`robot_state_publisher`, started by `description.launch.py` with the model.

| Path | Content |
|---|---|
| `urdf/rover.urdf.xacro` | the model, with its arguments described at the top; `rover_body`, `rover_gazebo`, `rover_ros2_control` and `rover_sensors` `.xacro` are included |
| `meshes/` | STL files, in Git LFS |
| `launch/description.launch.py` | `robot_state_publisher` with the model |
| `config/rover_kinematics.yaml` | wheel and rocker geometry derived from the CAD |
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

Launch arguments: `use_sim_time` (`false`), `model_arguments` (xacro arguments, empty for the model of the real rover), `joint_states` (the topic of the moving joints, empty for `mobility/joint_states`) and `names`, a YAML file `names: {name in the code: name to use}`.
`robot_description` and the fixed frames of the model go out under `base_footprint`. The moving joints come from
`mobility/joint_states`, which every target's adapter publishes: the eight wheel joints of the model are named
`fl_steer`, `fl_drive` to `br_drive`, and their axes are turned so that a positive steering angle points the wheel left and a
positive drive speed rolls the rover forward, so no node renames or flips anything. The four suspension joints are
fixed here (`fixed_rockers:=true`), because only Gazebo measures them. In Gazebo `rover_bringup` `joints.launch.py domain:=gazebo` starts the publisher with the simulator's xacro arguments and
its `gz/joint_states`, suspension included; `rover_gazebo` `gazebo.launch.py` spawns the model from that topic.

`controllers_file` has no default. The launch file that starts a simulator passes the controller settings.
Mesh paths are absolute `file://` URIs, because the model is spawned from a string and `package://` would not
resolve there.

## Test

```bash
rover test rover_description
```

Suite: `src/tests/unit/description/rover_description` (model, launch file). The limits file is tested in
`src/tests/ros2/config/rover_configs`. Frame names are checked against `src/tests/ros2/frames.yaml`.
