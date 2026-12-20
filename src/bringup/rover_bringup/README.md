# rover_bringup

Launch files that start a part of the rover. Each part is its own launch, started in its own terminal (or all at once
by `rover stack start`). Three of them include `joints.launch.py`, and none starts another part.

## Launch files

What each file starts. An indented line with a package name is a launch file of that package, included by the one
above it.

```
hardware.launch.py              the hardware of the real rover
  rover_can_bus     can.launch.py          the driver and manager of each bus, the supervisor
  rover_can_boards  boards.launch.py       one board node and one command mux per board
  rover_bench       bench.launch.py        the Bench
  joints.launch.py domain:=hardware        only when a wheel board is among the boards
    rover_description description.launch.py   robot_state_publisher
    rover_joints      joints.launch.py        wheel_joints
mobility.launch.py              the controls, the same four nodes on every target
  twist_mux, swerve_kinematics, wheel_controller, wheel_odometry
sim.launch.py sim:=gazebo       the Gazebo simulator
  rover_gazebo      gazebo.launch.py       gz sim, spawn, bridge, controllers, suspension
  joints.launch.py domain:=gazebo
    rover_description description.launch.py   robot_state_publisher
    rover_gazebo      adapter.launch.py       gazebo_adapter
sim.launch.py sim:=unity        the Unity simulator
  rover_unity       endpoint.launch.py     the ROS-TCP endpoint Unity connects to
  joints.launch.py domain:=unity
    rover_description description.launch.py   robot_state_publisher
    rover_unity       adapter.launch.py       unity_adapter
health.launch.py                battery, power box and computers
```

Started beside these, each in its own terminal: `rover_teleop` `teleop.launch.py` (the brake and the operator input),
`rover_arm_control` `arm_nodes.launch.py` (the arm) and `rover_ekf` `ekf.launch.py` (the position filter).

`joints.launch.py` is the one launch that depends on the target. It starts `robot_state_publisher` and the node that
answers the controls: `mobility/joint_states` and `mobility/joint_health` out, `mobility/effort_cmd` in. You rarely start
it yourself. `mobility.launch.py` has no target: `parameters:=hardware|gazebo|unity` only picks the file of values in
[configs/mobility/parameters](../../../configs/mobility/parameters/README.md).

| Launch file | Arguments |
|---|---|
| `hardware.launch.py` | `boards`, `buses`, `channel`, `supervisor`, `respawn`, `params`, `overrides`, `joints_params`, `names` |
| `joints.launch.py` | `domain` (required), `params`, `names`, `use_sim_time`, `model_arguments`, `model_joint_states`, and for Unity `unity_control`, `lockstep`, `link` |
| `mobility.launch.py` | `parameters` (default `hardware`), `publish_odom`, `publish_tf`, `use_sim_time`, `extra_params`, `names`, `drive_nodes` |
| `sim.launch.py` | `sim` (default `gazebo`); Gazebo: `world`, `gz_version`, `physics_engine`, `mass_scale`, `mesh_collision`, `gui`, `x`, `y`, `z`, `yaw`; Unity: `ros_ip`, `port`, `unity_control`, `lockstep`, `link`; both: `names` |
| `health.launch.py` | `nodes`, `computer`, `params`, `late_params`, `names`, `use_sim_time` |

`sim.launch.py` starts no brake, no controls and no keyboard window. Those are the separate launches below.

### The real rover

One launch per part. Start the hardware first, then the teleop with the brake, then the controls:

```bash
ros2 launch rover_bringup hardware.launch.py              # every bus, every board node, wheel_joints, the model
ros2 launch rover_teleop teleop.launch.py input:=joy      # the brake and the joystick; input:=none is the brake alone
ros2 launch rover_bringup mobility.launch.py              # the controls (parameters:=hardware is the default)
ros2 launch rover_arm_control arm_nodes.launch.py         # the arm, when wanted
```

### Gazebo

Each in its own terminal, in this order. `rover sim [world] [--headless]` runs the first one.

```bash
ros2 launch rover_bringup sim.launch.py world:=flat.sdf
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/gazebo.yaml   # the brake, the keyboard window
ros2 launch rover_bringup mobility.launch.py parameters:=gazebo
```

Add `input:=none` to the teleop when nobody drives by hand. For navigation, start the filter, SLAM and Nav2 by hand too:
[autonomy in Gazebo](../../autonomy/rover_nav2/README.md#autonomy-in-gazebo).

### Unity

Each in its own terminal, then press Play in Unity:

```bash
ros2 launch rover_bringup sim.launch.py sim:=unity
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/unity.yaml
ros2 launch rover_bringup mobility.launch.py parameters:=unity
```

The development modes of Unity are in the table under [Drive stack](#drive-stack).

### The mock and the bench

`ros2 launch rover_fakes mock.launch.py` starts the drive stack on a mock adapter, with no simulator.
`ros2 launch rover_fakes bench.launch.py` starts the real stack with fake wheel boards. Both start the brake and the
operator input too, and take `input:=keyboard`.

Do not run a full autonomy stack with `ROS_LOCALHOST_ONLY=1` or a localhost discovery range: it has more processes than
Fast DDS finds that way, and navigation can fail to come up.

Topic names are in [configs/mobility/names.yaml](../../../configs/mobility/names.yaml). Every launch file that takes
`names:=<file>` applies them, and the file renames some more.

## Drive stack

Every target runs `twist_mux` ([configs/mobility/mux.yaml](../../../configs/mobility/mux.yaml)), the one publisher of
`cmd_vel`: a teleop (`cmd_vel_teleop`) beats navigation (`cmd_vel_nav`) while it talks, and an engaged brake blocks
both. The collision monitor checks navigation's commands only. `robot_state_publisher` reads `mobility/joint_states`
(Gazebo: `gz/joint_states`).

**The brake runs in `teleop.launch.py`.** Without it the drive counts the brake as released: the rover moves and nothing
can brake it. Start the teleop before the controls, with `input:=none` when nobody drives by hand. One brake node runs on
the network, so a second teleop takes `brake:=false`.

Every target starts the brake released, so the rover moves on the first command. Brake with `X` or the brake button
of a teleop, or by the service, which also releases (the release waits `holdoff` after the last request):

```bash
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # false releases
```

After a release the drive moves once it has heard a zero command, also from a program that starts later.

Wheel odometry runs on every target and publishes `mobility/wheel_odom` (`publish_odom:=false` turns it off). The
parameters file says whether it also publishes `odom` to `base_footprint`: `hardware` and `unity` do, `gazebo` does not.
With a state estimator beside it give `publish_tf:=false`, as the estimator publishes it. The expected frames of every
target are in [frames.yaml](../../tests/ros2/frames.yaml).

A node's files load in this order: `configs/mobility/limits.yaml`, the node's own file (`configs/mobility/nodes/`), the
`parameters` file, `extra_params`, the clock (`use_sim_time`), then the file the launch writes for `publish_tf:=false`,
which has to win. So `extra_params` cannot undo it. `use_sim_time:=auto` is true for `parameters:=gazebo` only.

Unity has three modes, chosen by `unity_control` of `sim.launch.py` and the files of `mobility.launch.py`:

| Mode | `sim.launch.py sim:=unity` | `mobility.launch.py` |
|---|---|---|
| Unity runs the wheel loops (default) | `unity_control:=setpoint` | `parameters:=unity` |
| the loops run here, over TCP | `unity_control:=effort` | `parameters:=unity extra_params:=<repo>/configs/mobility/parameters/unity_effort.yaml` |
| the same, in lockstep | `unity_control:=effort lockstep:=true link:=rover` | `parameters:=unity use_sim_time:=true extra_params:=<repo>/configs/mobility/parameters/unity_lockstep.yaml` |
| Unity follows `cmd_vel` | `unity_control:=twist` | `parameters:=unity drive_nodes:=swerve_kinematics` |

Topic names are in `configs/mobility/names.yaml`, the rover's limits in `configs/mobility/limits.yaml`. See
[targets](../../../docs/structure/targets.md) and [how mobility is built](../../../docs/structure/mobility.md).

## The real rover

A joystick on another computer runs `teleop.launch.py input:=joy brake:=false` there, and `input:=none` on the rover, so
the brake stays on the rover when the link drops.

```bash
ros2 launch rover_bringup hardware.launch.py boards:=fr,fl channel:=can0=vcan0    # a part of the hardware, on a virtual bus
```

`boards:=` picks some boards and starts the buses they sit on; the other arguments pass on to the launches it includes.
`wheel_joints` and `arm_boards` command the boards over `hw/<board>/controls_command`, which the mux passes on as
`hw/<board>/command` unless the Bench holds the board, and read `hw/<board>/state` and `hw/<board>/health`. Restart any
part alone: the controls wait for `mobility/joint_states` or the boards' health, and a board node that loses its commands
stops its motors. The CAN interface has to be up first, see `rover_can_bus`. The arm nodes stop while the brake is
engaged, and move while the `brake` node is down. The board nodes talk to the drivers over the topics `can/<board>/rx`
and `tx`; they run in their own processes, outside the drivers' component container. Every other argument of the launch
files is documented in [CAN](../../../docs/can/README.md#canlaunchpy-arguments).

`mobility.launch.py`, `joints.launch.py` and the board launch files refuse a parameter file with a block of an old node
(`can_adapter`, `wheel`, `wrist`, `base`, `odrive`, `shoulder_actuator`, `base_sensor` and the like) and name the nodes
that replace it. Nodes started by hand with `ros2 run` are not checked this way.

## Test

```bash
rover test rover_bringup          # unit and ros2 suites
rover test sim rover_bringup      # the simulator tests (test_sim.py, test_autonomy_sim.py)
```

Suites: `src/tests/unit/bringup/rover_bringup` (launch files, targets, stop settings),
`src/tests/ros2/bringup/rover_bringup` (mobility launch, mux, parameter files, brake respawn, release hold) and
`src/tests/sim/bringup/rover_bringup`. The simulator tests start the parts with
`src/tests/sim/bringup/rover_bringup/sim_stack.launch.py`. The system checks of `mobility` and `can_hardware` (the CAN
system with the board nodes) are in `src/tests/ros2/system`.
