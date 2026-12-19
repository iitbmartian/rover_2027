# rover_bringup

Launch files. Per machine profiles for the Jetson, the NUC and laptops will join the simulator one.

| Launch file | Starts |
|---|---|
| `sim.launch.py` | Gazebo, controllers, suspension controller, the robot model, the drive stack, teleop |
| `pipeline.launch.py` | the simulator, state estimation, SLAM and navigation |
| `hardware.launch.py` | the hardware: the CAN drivers, managers and supervisor (`rover_can_bus` `can.launch.py`) and the board nodes (`rover_can_boards` `boards.launch.py`); arguments `boards`, `buses`, `channel`, `supervisor`, `respawn`, `params`, `overrides` |
| `mobility.launch.py` | the drive stack for `domain:=gazebo`, `unity` or `real`, as includes of the package launch files below, plus `twist_mux`; the real target starts `wheel_boards` and no hardware; the mock has `rover_fakes` `mock.launch.py` |

Each package with nodes has its own launch file that starts only its own nodes: `rover_can_bus` `can.launch.py`, `rover_can_boards` `boards.launch.py`, `rover_safety` `safety.launch.py`, `rover_teleop` `teleop.launch.py`, `rover_description` `description.launch.py`, `rover_drive_control` `mobility_nodes.launch.py`, `rover_joy` `joy.launch.py`, `rover_gazebo` and `rover_unity` `adapter.launch.py`, `rover_unity` `endpoint.launch.py`, `rover_fakes` `fakes.launch.py`, `rover_ekf`, `rover_slam` and `rover_nav2` their own. The launch files here only compose them: `mobility.launch.py` decides the files, names and clock of each part and includes the launch file of safety, drive control, teleop, description and the target's adapter, with the arguments `params`, `late_params`, `names` and `use_sim_time` (`NodeSettings` in `rover_node_kit`). `hardware.launch.py` includes `rover_can_bus` `can.launch.py` and `rover_can_boards` `boards.launch.py`. `mobility.launch.py` starts the controls only and never the hardware; on the real rover both run, in two terminals.

`pipeline.launch.py` sets the steering mode to `ackermann` when navigation starts. The SLAM database is deleted at every start unless
`delete_db_on_start:=false`.

Do not run the pipeline with `ROS_LOCALHOST_ONLY=1` or a localhost discovery range: it has more processes than Fast
DDS finds that way, and navigation can fail to come up.

Topic names are in [configs/mobility/names.yaml](../../../configs/mobility/names.yaml). The first three launch files take `names:=<file>` to rename some of them.

## Run

```bash
rover sim --autonomy flat          # everything, give goals with nav_rviz:=true
rover sim                          # flat ground with the teleop window
rover sim ledge --headless         # no windows
```

`launch/sim.launch.py` arguments: `world`, `gui`, `teleop` (in the terminal), `teleop_gui` (the window; `auto` is on unless `teleop:=true`, and both `true` is refused), `physics_engine`, `mass_scale`, `mesh_collision`, `drive_stack`, `sim`, `x`, `y`, `z`, `yaw`, `base_config_file` (the localisation settings that set the noise of the simulated IMU and GPS, [`localization_base.yaml`](../../autonomy/rover_localisation/rover_localization_base/config/localization_base.yaml) when empty).

## Drive stack

Every target also starts the brake, `twist_mux` and `model_joints`. `twist_mux` ([configs/mobility/mux.yaml](../../../configs/mobility/mux.yaml)) is the one
publisher of `cmd_vel`: a teleop (`cmd_vel_teleop`) beats navigation (`cmd_vel_nav`) while it talks, and an engaged
brake blocks both. The collision monitor checks navigation's commands only.

```bash
ros2 launch rover_fakes mock.launch.py
ros2 launch rover_fakes bench.launch.py          # the real stack on fake wheel boards
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard   # then press Play in Unity
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
```

Every target starts the brake released, so the rover moves on the first command. Brake with `X` or the brake button
of a teleop, or by the service, which also releases (the release waits `holdoff` after the last request):

```bash
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # false releases
```

After a release the drive moves once it has heard a zero command, also from a program that starts later.

Wheel odometry starts by itself (`publish_odom:=auto`) on every target but Gazebo and publishes `odom` to
`base_footprint`; `sim.launch.py` starts it in Gazebo too, without the transform, for `mobility/wheel_odom`, which the
localisation filters read; with `estimation:=true` the state estimator publishes it. The expected frames of every target are in
[frames.yaml](../../tests/ros2/frames.yaml).

Arguments of `mobility.launch.py`: `domain`, `input` (`keyboard`, `keyboard_terminal`, `joy`, `none`), `include_sim`, `world`, `gui`,
`publish_odom`, `use_sim_time`, `extra_params`, `names`, `keyboard_prefix`, and for Unity `unity_control` (`setpoint`, `effort`, `twist`), `lockstep`, `link`, `estimation`, `start_endpoint`, `ros_ip`.

A node's files load in this order: `configs/mobility/limits.yaml`, the node's own file (`configs/mobility/nodes/`), the target's file, `extra_params`, the clock (`use_sim_time`), then the files the launch writes for a value that has to win: `remote` for
the wheel loops and `mobility_health` (Unity `setpoint` mode), `publish_tf: false` for the odometry (with
`estimation:=true`), and the lockstep and `publish_effort: false` files of the Unity adapter. So `extra_params` cannot
undo those.

Topic names are in `configs/mobility/names.yaml`, the rover's limits in `configs/mobility/limits.yaml`. See
[targets](../../../docs/structure/targets.md).

## Hardware and controls on the real rover

The hardware and the controls are two launches. Start the hardware first, then the controls:

```bash
ros2 launch rover_bringup hardware.launch.py                          # every bus, every board node, the supervisor
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy  # the controls: wheel_boards, drive, brake, teleop
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy arm:=true   # plus the arm controls
ros2 launch rover_bringup hardware.launch.py boards:=fr,fl channel:=can0=vcan0    # a part of the hardware, on a virtual bus
```

`hardware.launch.py` starts the driver and manager of each bus, the supervisor and a board node `<board>_board` for each board (`boards:=` picks some, and starts the buses they sit on; `buses:=`, `channel:=`, `supervisor:=`, `respawn:=`, `params:=`, `overrides:=` pass on to the two launches it includes). `mobility.launch.py` starts `wheel_boards` of `rover_drive_control` and, with `arm:=true`, `arm_boards` of `rover_arm_control`; they command the board nodes over `hw/<board>/command` and read `hw/<board>/state` and `hw/<board>/health`. Restart either one alone: the controls wait for the boards' health, and a board node waits for a zero command. The CAN interface has
to be up first, see `rover_can_bus`. The arm nodes stop while the brake is engaged, and
move while the `brake` node is down. The board nodes talk to the drivers over the topics `can/<board>/rx` and `tx`; they run in their own
processes, outside the drivers' component container. Every other argument of the launch files is documented in
[CAN](../../../docs/can/README.md#canlaunchpy-arguments).

`mobility.launch.py` and the board launch files refuse a parameter file with a block of an old node
(`can_adapter`, `wheel`, `wrist`, `base`, `odrive`, `shoulder_actuator`, `base_sensor` and the like) and name the nodes that replace it. Nodes started by
hand with `ros2 run` are not checked this way.

## Test

```bash
rover test rover_bringup          # unit and ros2 suites
rover test sim rover_bringup      # the simulator tests (test_sim.py, test_autonomy_sim.py)
```

Suites: `src/tests/unit/bringup/rover_bringup` (launch files, targets, stop settings),
`src/tests/ros2/bringup/rover_bringup` (mobility launch, mux, parameter files, brake respawn, release hold) and
`src/tests/sim/bringup/rover_bringup`. The system checks of `mobility` and `can_hardware` (the CAN system with the board nodes) are in `src/tests/ros2/system`.
