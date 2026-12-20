# rover_drive_control

The drive stack of the four wheel steer rover. It turns a body command into joint efforts and knows no board, sensor,
sign or wheel count: its only feedback is `mobility/joint_states`. The same nodes run on every target; only the node that
publishes `joint_states` and takes `effort_cmd` changes (`wheel_joints` of
[rover_joints](../../../hardware/joints/rover_joints/README.md) on the real rover, or the adapter of a simulator or the
mock).

<p align="center"><img src="diagrams/mobility.svg" alt="cmd_vel goes through swerve_kinematics and wheel_controller to the adapter, which answers with joint_states for the loops, the odometry and the robot model"></p>

`cmd_vel` and `safety/brake` go in; `swerve_kinematics` makes the wheel setpoints, `wheel_controller` turns them into
`mobility/effort_cmd`, and the adapter of the target answers with `mobility/joint_states`. Everything that needs to know
where the wheels are reads that one topic. The drawing is made from `diagrams/mobility.flow.yaml`.

## Usage

    ros2 launch rover_bringup mobility.launch.py                            # the controls of the real rover
    ros2 launch rover_bringup mobility.launch.py parameters:=gazebo         # the same nodes in Gazebo (or unity)
    ros2 launch rover_fakes mock.launch.py input:=keyboard                  # the mock target, no hardware
    ros2 launch rover_bringup mobility.launch.py drive_nodes:=wheel_controller   # the loops alone
    ros2 topic echo mobility/state                                          # the drive state and its reason
    ros2 topic echo mobility/joint_health                                   # why joint_states are or are not published

## What all

| Node | Does |
|---|---|
| `swerve_kinematics` | body motion, steering mode and steering rate to wheel angles and speeds |
| `wheel_controller` | the eight loops, brake and stale input checks, `mobility/state` |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_footprint` where no state estimator runs. A message without all four steering angles and all four drive speeds gives no motion: the pose does not advance and nothing is published |

`robot_state_publisher` reads `mobility/joint_states` directly: the wheel joints of the robot model are named
`fl_steer` to `br_drive` and their axes are turned so that every sign is +1. There is no node that renames joints. The
four suspension joints are fixed in the model on every target but Gazebo, where the publisher reads the simulator's own
`gz/joint_states`.

`mobility.launch.py` starts the controls only, the same four nodes on every target (`parameters:=hardware|gazebo|unity`
picks the values). The boards and `wheel_joints` come from `rover_bringup` `hardware.launch.py`, the simulator and its
adapter from `sim.launch.py`, the brake and the operator input from `rover_teleop` `teleop.launch.py`
([the whole list](../../../bringup/rover_bringup/README.md#launch-files)). How the layers fit together, and where each value
lives: [how mobility is built](../../../../docs/structure/mobility.md) and
[its layers](../../../../docs/structure/mobility-layers.md).

## Where things are

| Folder or file | Holds |
|---|---|
| `steering/` | kinematics node, the mode registry and mode switch, command gate and timeouts, explicit mode's steering rate |
| `loops/` | controller node, the eight loops, safety states, loop inputs, the rest rule after a loss of `joint_states` |
| `pid/` | one loop and its gains |
| `outputs/` | effort, remote loop settings and enable, diagnostics, drive state |
| `odometry/` | odometry node, the fit of one message to a body motion, and pose integration |
| `settings.py` | required parameters, and where each node's file and the names are (`PackageFiles`) |
| `config/` | `names.yaml`; the tuned `steering.yaml`, `loops.yaml`, `odometry.yaml` are in `configs/mobility/nodes/` |

| Topic | Type | Direction | Holds |
|---|---|---|---|
| `mobility/joint_states` | `sensor_msgs/JointState` | in | `fl_steer` ... `br_drive`: angle (rad) and speed (rad/s) of each joint. Only with all four steering joints fresh; a drive joint that is not fresh is left out |
| `mobility/effort_cmd` | `sensor_msgs/JointState` | out | effort -1 to 1 of each of the eight joints, from `wheel_controller` |

## Steering modes

`cmd_vel` means body motion in every mode; in `explicit` mode `linear.x` drives and `mobility/steer_rate_cmd` (`Float64`, rad/s, left positive) turns all four wheels. Each counts as zero after `command_timeout`.

The modes are defined once, in `configs/mobility/nodes/steering.yaml` (`modes`, `mode_map`, and `mode` for the one at start). No other
package carries a list of modes.

| Name | Type | Use |
|---|---|---|
| `mobility/set_steer_mode` | `rover_msgs/srv/SetSteerMode` | service of `swerve_kinematics`: `mode` in, `success` and `message` out. An unknown name is refused with the reason and the mode stays |
| `mobility/steer_mode` | `std_msgs/String`, latched | the mode in use, at start and at every change; `wheel_controller`, Unity and diagnostics follow it |
| `mobility/steer_modes` | `rover_msgs/msg/SteerModes`, latched | the modes in operator order, and per mode what linear x, linear y and angular z mean: `speed`, `yaw`, `spin`, `aim` (a steering rate) or `none` |

A front end learns the modes from `mobility/steer_modes` and asks for one through the service, as `rover_teleop` does.

## Drive state

`wheel_controller` publishes `rover_msgs/DriveStatus` on `mobility/state` (latched, at every change and at
`state_rate`): the state, the brake, the steering mode in use and the reason. Without `joint_states` for
`feedback_timeout` the state is `feedback_stale` and the reason `no_joint_states`. A drive joint that is not in a message
that came is named in the reason, as `fl_drive: no speed, feed forward only`. Each state is the message constant of its
name in capitals, as `brake_cut` is `BRAKE_CUT`.

<p align="center"><img src="diagrams/drive_state.svg" alt="The brake, joint_states age and setpoint age decide the drive state"></p>

## Safety

The drive runs whenever the brake is released and its inputs are fresh. It holds the wheels still on a brake, cuts the
effort of every joint when `joint_states` stop (and keeps it cut after they return until the command has been at rest
once), lets a drive joint without a speed run on feed forward, waits for a zero command after a release and holds the
wheels when the setpoints go stale. The rules, the `remote: true` behaviour and the states are in
[docs/SAFETY.md](docs/SAFETY.md). The brake is software only.

## Brake and operator input

The `brake` node is in [rover_teleop](../../teleop/rover_teleop/README.md#the-brake): it serves `safety/brake_request`
(`std_srvs/srv/SetBool`, true stops, false releases) and publishes `safety/brake`. It starts released, and only a
person engages it. The drive keeps the last `safety/brake` state it heard. A silent `cmd_vel` (`command_timeout`)
counts as zero: [docs/SAFETY.md](docs/SAFETY.md#timeouts). The keyboard and joystick front ends are in
[rover_teleop](../../teleop/rover_teleop/README.md).

## Health

Nothing here judges the joints. `wheel_joints` reports them on `mobility/joint_health`, and `wheel_controller` says what
the loops do on `mobility/state`. The operator dashboard and the panel show the drive from those two topics.

## Settings

Every value is in a YAML file, and a node started without its file stops and names the missing parameter. The tuned
files are in [configs/mobility/nodes/](../../../../configs/mobility/README.md), read through `ConfigFiles`. A target's
file, such as `rover_fakes/config/mock_drive.yaml`, is loaded after these. Speeds and angle limits are in
`configs/mobility/limits.yaml`. Topic names are in `config/names.yaml` and `contract.yaml`.

## Check that it works

```bash
ros2 node list | grep -E 'twist_mux|swerve_kinematics|wheel_controller|wheel_odometry'   # the four controls
ros2 topic echo mobility/state                                  # state, brake, steering mode, reason
ros2 topic echo mobility/steer_mode --once                      # the mode in use
ros2 topic hz mobility/wheel_setpoints                          # swerve_kinematics answers cmd_vel
ros2 topic hz mobility/effort_cmd                               # wheel_controller answers the setpoints
ros2 topic hz mobility/joint_states                             # the adapter answers the efforts
ros2 topic echo mobility/diagnostics --once --field status      # a warning per joint that saturates or gives no speed
ros2 topic echo mobility/wheel_odom --once                      # the pose from the wheels
ros2 param get /wheel_controller feedback_timeout               # 0.2
ros2 param get /swerve_kinematics command_timeout               # 0.5
ros2 service call /mobility/set_steer_mode rover_msgs/srv/SetSteerMode "{mode: crab}"
```

## Troubleshooting

`mobility/state` has the state and a `reason`. Why the joints are missing is on `mobility/joint_health`, which this
package does not read.

| State | Reason | Cause | What to do |
|---|---|---|---|
| `running` | empty, or `fl_drive: no speed, feed forward only` | the loops follow the setpoints; a named drive joint is missing from `joint_states` and runs on feed forward | for a named joint read `mobility/joint_health` |
| `feedback_stale` | `no_joint_states` | no `mobility/joint_states` for `feedback_timeout` (0.2 s, 0.5 s on the rover): every effort is zero | `mobility/joint_health` names the joint and its reason; for the rover see [rover_joints](../../../hardware/joints/rover_joints/README.md#troubleshooting) |
| `feedback_stale` | `joint_states are back, waiting for the command to be at rest` | the messages came back, and the setpoints have not been below `rest_speed` yet | send a zero command, or let the stick go |
| `setpoints_stale` | `no fresh setpoints` | `swerve_kinematics` never sent setpoints, or died with `stale_brake: false` | `ros2 node list`; start `mobility.launch.py` |
| `braking_stale` | `setpoints stopped arriving, wheels held still` | the same, with `stale_brake: true` | the same |
| `brake_cut` | `brake engaged, effort cut` | `safety/brake` is true and `brake_hold` is false or `joint_states` are missing | release the brake |
| `braking` | `brake engaged, wheels held still` | `safety/brake` is true | release it ([rover_teleop](../../teleop/rover_teleop/README.md#the-brake)) |
| `init` | `not judged yet` | the node has just started | wait |

| Symptom | Cause | What to do |
|---|---|---|
| the rover does not move after a brake release | the drive waits for a zero command | send zero once; a zero in the first `release_settle` (0.2 s) does not count |
| `cmd_vel` does nothing | `twist_mux` has no source: it listens to `cmd_vel_teleop` and `cmd_vel_nav` | `ros2 topic echo cmd_vel`; check the teleop; priorities are in `configs/mobility/mux.yaml` |
| a command stops after 0.5 s | `command_timeout` counts a silent `cmd_vel` as zero, and `mobility/diagnostics` warns on `mobility/cmd_vel` | publish at 10 Hz or more |
| a wheel drives but the speed loop does nothing | its drive joint is missing from `joint_states`: the reason names it | read `mobility/joint_health` |
| a wheel turns the wrong way | the joint side: the sign and calibration of `wheel_joints` (`configs/joints/mobility`), not a gain here | `rover calibrate sensors` |
| the steering hunts or buzzes at standstill | the gains of the target (`configs/mobility/parameters/`) | [recalculate them](../../../../configs/mobility/parameters/README.md#recalculate-then-check-on-the-rover) |
| `set_steer_mode` answers `success: false` | the name is not on `mobility/steer_modes` | use one it lists |
| the launch refuses `drive_nodes:` | a name that the launch does not start | the message lists the nodes |

## Test

```bash
rover test rover_drive_control
```

Suites: `src/tests/unit/controls/mobility/rover_drive_control` (steering modes, loops, recorded behaviour, rest rule,
drive state, odometry, launch file) and `src/tests/ros2/controls/mobility/rover_drive_control` (nodes, processes,
mode service). The state diagram is drawn from `diagrams/drive_state.flow.yaml`.
