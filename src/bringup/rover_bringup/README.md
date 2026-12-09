# rover_bringup

Launch files. Per machine profiles for the Jetson, the NUC and laptops will join the simulator one.

| Launch file | Starts |
|---|---|
| `sim.launch.py` | Gazebo, controllers, suspension controller, the robot model, the drive stack, teleop |
| `pipeline.launch.py` | the simulator, state estimation, SLAM and navigation |
| `mobility.launch.py` | the drive stack for `domain:=gazebo`, `unity` or `real`, as includes of the package launch files below, plus `twist_mux` and the real adapter; the mock has `rover_fakes` `mock.launch.py` |
| `can_hardware.launch.py` | the real CAN system: driver, the sensor and actuator node of every board, `can_manager` |

Each package with nodes has its own launch file that starts only its own nodes: `rover_can` `can.launch.py`, `rover_actuators` `actuators.launch.py`, `rover_sensors` `sensors.launch.py`, `rover_safety` `safety.launch.py`, `rover_teleop` `teleop.launch.py`, `rover_description` `description.launch.py`, `rover_drive_control` `mobility_nodes.launch.py`, `rover_joy` `joy.launch.py`, `rover_gazebo` and `rover_unity` `adapter.launch.py`, `rover_unity` `endpoint.launch.py`, `rover_fakes` `fakes.launch.py`, `rover_ekf`, `rover_slam` and `rover_nav2` their own. The launch files here only compose them: `mobility.launch.py` decides the files, names and clock of each part and includes the launch file of safety, drive control, teleop, description and the target's adapter, with the arguments `params`, `late_params`, `names` and `use_sim_time` (`NodeSettings` in `rover_node_kit`). `can_hardware.launch.py` keeps its one component container here, since only this package may depend on both `rover_actuators` and `rover_sensors`; it takes its board nodes and their files from `BoardNodes` of `rover_configs`, as `actuators.launch.py` and `sensors.launch.py` do.

`pipeline.launch.py` sets the steering mode to `ackermann` when navigation starts. The SLAM database is deleted at every start unless
`delete_db_on_start:=false`.

Do not run the pipeline with `ROS_LOCALHOST_ONLY=1` or a localhost discovery range: it has more processes than Fast
DDS finds that way, and navigation can fail to come up.

Topic names are in `config/names.yaml`. The first three launch files take `names:=<file>` to rename some of them.

## Run

```bash
rover sim --autonomy flat          # everything, give goals with nav_rviz:=true
rover sim                          # flat ground with the teleop window
rover sim ledge --headless         # no windows
```

`launch/sim.launch.py` arguments: `world`, `gui`, `teleop` (in the terminal), `teleop_gui`, `physics_engine`, `mass_scale`, `mesh_collision`, `drive_stack`, `sim`, `x`, `y`, `z`, `yaw`.

## Drive stack

Every target also starts the e-stop, `twist_mux` and `model_joints`. `twist_mux` (`config/mux.yaml`) is the one
publisher of `cmd_vel`: a teleop (`cmd_vel_teleop`) beats navigation (`cmd_vel_nav`) while it talks, and an engaged
e-stop blocks both. The collision monitor checks navigation's commands only.

```bash
ros2 launch rover_fakes mock.launch.py
ros2 launch rover_fakes bench.launch.py          # the real adapter on fake wheel boards
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard   # then press Play in Unity
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
```

Every target, the simulators too, starts with the e-stop engaged. Release it with `X` or the RELEASE button of a
teleop, the joystick e-stop button, or:

```bash
ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: false}"
```

After a release the drive moves once it has heard a zero command, also from a program that starts later.

Wheel odometry starts by itself (`publish_odom:=auto`) on every target but Gazebo and publishes `odom` to
`base_footprint`; with `estimation:=true` the state estimator publishes it. The expected frames of every target are in
[frames.yaml](../../tests/ros2/frames.yaml).

Arguments: `domain`, `input` (`keyboard`, `keyboard_terminal`, `joy`, `none`), `include_sim`, `world`, `gui`,
`publish_odom`, `use_sim_time`, `extra_params`, `actuator_directions` and `sensor_directions` (real), `names`, `keyboard_prefix`, and for Unity `unity_control` (`setpoint`, `effort`, `twist`), `start_endpoint`, `ros_ip`.

Topic names are in `config/names.yaml`, the rover's limits in `rover_description/config/rover_limits.yaml`. See
[targets](../../../docs/structure/targets.md).

## CAN hardware

```bash
ros2 launch rover_bringup can_hardware.launch.py                    # on can0
ros2 launch rover_bringup can_hardware.launch.py channel:=vcan0 composed:=false
```

The arm nodes move only with the `estop` node of `mobility.launch.py` running and released.

For each board kind (wheels, wrist, link base, gripper, ODrives) a node of `rover_sensors` and one of
`rover_actuators` start, then the `rover_can` driver, last. The CAN interface has to be up first, see `rover_can`.

| Argument | Default | Meaning |
|---|---|---|
| `buses` | every bus with boards | e.g. `can0`; one `can_bus` and `can_manager` per bus, those of `can1` named `can_bus_can1`, `can_manager_can1` |
| `channel` | from `configs/can/buses.yaml` | CAN interface for every bus started (tests: `vcan0`) |
| `composed` | `true` | one component container with intra-process messages, `false`: a process for each node |
| `respawn` | `true` | restart a process that died, a new container gets every component again |
| `boards` | empty: all | boards running from the start, e.g. `fr,fl`; the others stay stopped until `can_bus/set_boards` |
| `manager` | `true` | start `can_manager` of `rover_can` in a process of its own (left out when it is not built) |
| `topics` | `rover_can/config/can_topics.yaml` | topic and service names of all these nodes |
| `can_params` | `rover_configs` `can/driver.yaml` | drivers; boards and frames follow from `configs/` |
| `wheel_params` | `rover_actuators/config/wheels.yaml` | wheel boards, what is sent |
| `wheel_sensor_params` | `rover_sensors/config/wheels.yaml` | wheel boards, readings |
| `arm_params` | `rover_actuators/config/arm.yaml` | wrist, link base, gripper, ODrives, what is sent |
| `arm_sensor_params` | `rover_sensors/config/arm.yaml` | the arm, readings |
| `actuator_directions` | `rover_actuators/config/directions.yaml` | which way every motor and the servo turns, swapped motors |
| `sensor_directions` | `rover_sensors/config/directions.yaml` | which way every sensor counts, the limit switches |
| `manager_params` | `rover_configs` `can/manager.yaml` | `can_manager` |

`mobility.launch.py` and `can_hardware.launch.py` refuse a parameter file with a block of an old node
(`can_adapter`, `wheel`, `wrist`, `base`, `gripper`, `odrive`) and name the nodes that replace it, and a
directions file that sets anything the shipped `directions.yaml` of its side does not list. Nodes started by
hand with `ros2 run` are not checked this way.
