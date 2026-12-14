# Startup and launch

## Launch files

| Launch file | Package | Starts |
|---|---|---|
| `mobility.launch.py` | `rover_bringup` | a whole target: e-stop, `twist_mux`, the drive nodes, the adapter, optionally teleop, arm, simulator, hardware drivers |
| `mobility_nodes.launch.py` | `rover_drive_control` | the drive nodes alone |
| `safety.launch.py` | `rover_safety` | the `estop` node, restarted if it dies |

`rover launch mobility` is the short name of `mobility.launch.py` (`tools/config.yaml`).

## Start order

![Start order of the parts of mobility.launch.py](diagrams/startup-order.svg)

*The order in which `mobility.launch.py` lists its parts. Launch starts them together, so the nodes do not rely on the order.*

`mobility.launch.py` starts `mobility_health` by default beside `wheel_controller` on every target except `unity_control:=twist`.
Nothing moves at start. The `estop` node starts released. `swerve_kinematics` sends zero setpoints until a `cmd_vel` arrives,
`wheel_controller` outputs zero effort while its state is `init` or while feedback or setpoints are missing, and the drive waits
for a zero command after a release. A node that cannot find a required parameter stops and names it.

## mobility.launch.py arguments

| Argument | Default | Meaning |
|---|---|---|
| `domain` | required: `gazebo`, `real`, `unity` | what the stack drives |
| `input` | `none` | `keyboard`, `keyboard_terminal`, `joy`, `none` |
| `include_sim` | false | gazebo: also start the simulator |
| `world`, `gui` | `empty_world.sdf`, true | simulator world and window |
| `publish_odom` | `auto` | `wheel_odometry`; auto means every target but gazebo |
| `use_sim_time` | `auto` | auto means gazebo only |
| `extra_params` | empty | one more parameter file, loaded after the target files |
| `names` | empty | a file renaming topics of `configs/mobility/names.yaml` |
| `unity_control` | `setpoint` | unity: `setpoint` (loops in Unity), `effort` (loops here), `twist` (Unity follows `cmd_vel`) |
| `lockstep`, `link` | false, empty | unity effort mode: Unity steps only when answered |
| `estimation` | false | unity: also start `rover_ekf` with the IMU |
| `arm` | false | also start the arm controls |
| `control_mode` | `file` | `file` keeps the value of `loops.yaml` (`classic`); `classic` or `dynamic` sets it ([dynamic-mode](dynamic-mode.md)) |
| `autotune` | false | start the auto tuner in place of `swerve_kinematics`, with `gain_changes` true ([auto-tuner](auto-tuner.md)) |
| `can`, `can_channel`, `actuator_directions`, `sensor_directions` | false, empty | real: hardware drivers and settings, see [rover_bringup](../../src/bringup/rover_bringup/README.md) |
| `start_endpoint`, `ros_ip` | true, `127.0.0.1` | unity: the ROS TCP endpoint |
| `keyboard_prefix` | `gnome-terminal --wait --` | terminal for `keyboard_terminal` |

The mock target has its own launch file, `rover_fakes mock.launch.py`.

## Examples

```bash
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=real can:=true input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true control_mode:=dynamic
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true autotune:=true
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health
```

## mobility_nodes.launch.py arguments

| Argument | Default | Meaning |
|---|---|---|
| `nodes` | `swerve_kinematics,wheel_controller,wheel_odometry` | drive nodes to start, comma separated: `swerve_kinematics`, `wheel_controller`, `wheel_odometry`, `mobility_health`, `model_joints`, `autotune` |
| `model` | false | also start `model_joints` |
| `health` | false | also start `mobility_health` |
| `params`, `late_params`, `names`, `use_sim_time` | | the arguments of `NodeSettings` in `rover_node_kit` |

`mobility.launch.py` starts `swerve_kinematics` always, or `autotune` instead of it with `autotune:=true`. Unless
`unity_control:=twist` it adds `wheel_controller` and `mobility_health`, and adds `wheel_odometry` as `publish_odom` says. It
always adds `model_joints`.

## Refusals at launch

`mobility.launch.py` raises an error in these cases:

- a parameter file raises a limit of `limits.yaml`
- a file holds a block for a node that was renamed or removed
- `lockstep:=true` is used outside Unity effort mode
- `can:=true` is used outside `domain:=real`
- `estimation:=true` is used outside Unity
- `control_mode:=dynamic` is used with `unity_control` other than `effort`
- `autotune:=true` is used with `unity_control` other than `effort`, or together with `control_mode:=dynamic`
- `names` holds a name that is not a name of the drive stack
