# rover_drive_control

The drive stack of the four wheel steer rover. The same nodes run on every target; only the
adapter and its settings file differ.

```
cmd_vel, steer_rate_cmd -> swerve_kinematics -> wheel_controller (8 PIDs) -> effort_cmd -> adapter -> motors
                                                      ^------------- wheel_feedback ----------'
```

| Node | Does |
|---|---|
| `swerve_kinematics` | body motion, steering mode and steering rate to wheel angles and speeds |
| `wheel_controller` | the eight loops, arming, e-stop and stale input checks, `mobility/state` |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_footprint` where no state estimator runs |
| `model_joints` | `joint_states` under the robot model's names; started by `rover_bringup` on every target, here with `model:=true` |

The adapters of every target (mock, Gazebo, Unity, real) are in `rover_actuators`. This package's nodes alone:
`ros2 launch rover_drive_control mobility_nodes.launch.py`. A whole target is started by
`rover_bringup mobility.launch.py`.

## Where things are

| Folder or file | Holds |
|---|---|
| `steering/` | kinematics node, command gate and timeouts, explicit mode's steering rate |
| `loops/` | controller node, the eight loops, safety states, arming, loop inputs |
| `pid/` | one loop and its gains |
| `outputs/` | effort, remote loop settings and enable, diagnostics, drive state |
| `odometry/` | odometry node and pose integration |
| `model/` | model joint node and its name map |
| `settings.py` | required parameters, config files and names |
| `config/` | `steering.yaml`, `loops.yaml`, `odometry.yaml`, `model.yaml`, `names.yaml` |

## Commands

`cmd_vel` means body motion in every mode. In `explicit` mode its `linear.x` drives, and `mobility/steer_rate_cmd`
(`std_msgs/Float64`, rad/s, left positive) turns all four wheels together. Each of the two counts as zero after
`command_timeout`.

## Drive state

`wheel_controller` publishes `rover_msgs/DriveState` on `mobility/state` (latched, at every change and at
`state_rate`): the state, armed, e-stop, the last steering mode heard and the reason.

![The e-stop, arming, feedback age and setpoint age decide the drive state](diagrams/drive_state.svg)

## Safety

- Zero effort when disarmed, or when any joint's feedback or the setpoints are old.
- On e-stop the wheels are held still with the motors (`estop_brake`). Without feedback, or disarmed, the effort
  is cut instead.
- With `remote: true` (the loops run elsewhere, as in Unity) the same states apply. `mobility/controller_enable` is true while running
  and while braking, and false in every other state, so the loops elsewhere hold the wheels on the stopped
  setpoints of `swerve_kinematics` during an e-stop and cut the effort when braking is not possible.
- After an e-stop release the rover waits for a zero command, so a stick held through the stop does not drive.
  A zero in the first `release_settle` seconds does not count: a teleop that has not heard the release yet still
  sends the zero of the stop, and its held stick follows. Only a zero ends the wait, however long after the release
  the first command comes, so a program that drives sends one zero first. The wait is one for the whole drive:
  `cmd_vel` does not name its sender, so a zero from any of them ends it.
  Nav2 sends no zero itself: `goal_cancel` of `rover_nav2` sends one after each release.
- `mobility/arm true` is refused while a wheel speed setpoint is above `arm_max_speed`: `swerve_kinematics` keeps
  ramping while disarmed, so arming at once would start the loops at the full setpoint. Stop the command, then arm.
  Without fresh setpoints it is accepted.
- If the setpoints go stale while the feedback is fresh (the kinematics node died), the wheels are held still like on an
  e-stop (state `braking_stale`, `stale_brake`). Not with `remote: true`, and never before the first setpoint came.
- With `remote: true` the enable is dropped for `remote_reset_time` when a brake ends, so the loops elsewhere reset
  their integrators like the local ones do. They keep them when braking starts, since cutting the loops there
  would drop the brake.
- The real rover starts disarmed: `ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"`.
- The e-stop is software only.

## E-stop and operator input

The `estop` node is in [rover_safety](../../safety/rover_safety/README.md), the keyboard and joystick
front ends in [rover_teleop](../../teleop/rover_teleop/README.md).

`estop_timeout` (1.5 s) of `swerve_kinematics` and `wheel_controller` here, and of `drive_actuator` in
`rover_actuators`: that long without a `safety/estop` message counts as an e-stop, so a dead or frozen `estop` node
stops the wheels. The age is wall time, also on simulated time. When the messages return, their state is followed
again. The arm nodes of `rover_actuators` have the same setting in `arm.yaml`.

A `cmd_vel` silent for `command_timeout` counts as zero. When its last command asked for motion, `mobility/cmd_vel` on
`mobility/diagnostics` warns. A zero before the silence is a normal stop and stays ok.

## Settings

Every value is in `config/`, and a node started without its file stops and names the missing parameter. A target's
file, such as `rover_fakes/config/mock.yaml`, is loaded after these. Speeds and angle limits are in
`rover_description/config/rover_limits.yaml`. Topic names are in `config/names.yaml` and `contract.yaml`.
