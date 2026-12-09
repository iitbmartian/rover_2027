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
| `wheel_controller` | the eight loops, e-stop and stale input checks, `mobility/state` |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_footprint` where no state estimator runs |
| `model_joints` | `joint_states` under the robot model's names; started by `rover_bringup` on every target, here with `model:=true` |
| `mobility_health` | for debugging: whether data comes from every wheel and commands go to every wheel, on `mobility/health`; started with `health:=true` |

The adapters of every target (mock, Gazebo, Unity, real) are in `rover_actuators`. This package's nodes alone:
`ros2 launch rover_drive_control mobility_nodes.launch.py` (`nodes:=` picks some, `model:=true` adds `model_joints`, `health:=true` adds `mobility_health`). A whole target is started by
`rover_bringup mobility.launch.py`.

## Where things are

| Folder or file | Holds |
|---|---|
| `steering/` | kinematics node, the mode registry and mode switch, command gate and timeouts, explicit mode's steering rate |
| `loops/` | controller node, the eight loops, safety states, loop inputs |
| `pid/` | one loop and its gains |
| `outputs/` | effort, remote loop settings and enable, diagnostics, drive state |
| `odometry/` | odometry node and pose integration |
| `model/` | model joint node and its name map |
| `health/` | health node and its diagnostic rows; `health/rules/` holds the arrival log, the wheel links and the verdict |
| `settings.py` | required parameters, config files and names |
| `config/` | `steering.yaml`, `loops.yaml`, `odometry.yaml`, `model.yaml`, `health.yaml`, `names.yaml` |

## Commands

`cmd_vel` means body motion in every mode. In `explicit` mode its `linear.x` drives, and `mobility/steer_rate_cmd`
(`std_msgs/Float64`, rad/s, left positive) turns all four wheels together. Each of the two counts as zero after
`command_timeout`.

## Steering modes

The modes are defined once, in `config/steering.yaml` (`modes`, `mode_map`, and `mode` for the one at start). No other
package carries a list of modes.

| Name | Type | Use |
|---|---|---|
| `mobility/set_steer_mode` | `rover_msgs/srv/SetSteerMode` | service of `swerve_kinematics`: `mode` in, `success` and `message` out. An unknown name is refused with the reason and the mode stays |
| `mobility/steer_mode` | `std_msgs/String`, latched | the mode in use, at start and at every change; `wheel_controller`, Unity and diagnostics follow it |
| `mobility/steer_modes` | `rover_msgs/msg/SteerModes`, latched | the modes in operator order, and per mode what linear x, linear y and angular z mean: `speed`, `yaw`, `spin`, `aim` (a steering rate) or `none` |

A front end learns the modes from `mobility/steer_modes` and asks for one through the service, as `rover_teleop` does.

## Drive state

`wheel_controller` publishes `rover_msgs/DriveState` on `mobility/state` (latched, at every change and at
`state_rate`): the state, the e-stop, the steering mode in use and the reason. While wheels have old feedback the reason
names them, as `fl: no feedback for 0.4 s`.

![The e-stop, feedback age and setpoint age decide the drive state](diagrams/drive_state.svg)

## Safety

- Zero effort when the setpoints are old, and for every wheel whose feedback is old. The drive is always armed, so it
  runs whenever the e-stop is released and the inputs are fresh.
- On e-stop the wheels are held still with the motors (`estop_brake`). Without feedback from any wheel the effort
  is cut instead, and a wheel with old feedback gets no effort while the others brake.
- With `remote: true` (the loops run elsewhere, as in Unity) the same states apply. `mobility/controller_enable` is true while running
  and while braking, and false in every other state, so the loops elsewhere hold the wheels on the stopped
  setpoints of `swerve_kinematics` during an e-stop and cut the effort when braking is not possible.
- After an e-stop release the rover waits for a zero command, so a stick held through the stop does not drive.
  A zero in the first `release_settle` seconds does not count: a teleop that has not heard the release yet still
  sends the zero of the stop, and its held stick follows. Only a zero ends the wait, however long after the release
  the first command comes, so a program that drives sends one zero first. The wait is one for the whole drive:
  `cmd_vel` does not name its sender, so a zero from any of them ends it.
  Nav2 sends no zero itself: `goal_cancel` of `rover_nav2` sends one after each release.
- If the setpoints go stale while the feedback is fresh (the kinematics node died), the wheels are held still like on an
  e-stop (state `braking_stale`, `stale_brake`). Not with `remote: true`, and never before the first setpoint came.
- With `remote: true` the enable is dropped for `remote_reset_time` when a brake ends, so the loops elsewhere reset
  their integrators like the local ones do. They keep them when braking starts, since cutting the loops there
  would drop the brake.
- Feedback is judged per wheel. A lost or restarted wheel board gives zero effort for that wheel only, and resets its
  loops. The other wheels keep running and the state stays `running`. The wheel runs again on its own, from a fresh
  integrator and the setpoints of that moment, as soon as its feedback is fresh. A steering joint with old feedback also
  stops the drive loop of its wheel, which needs the steering angle; a drive joint with old feedback leaves its
  steering loop running. The state is `feedback_stale` only when no wheel has fresh feedback.
- The stale wheels are named in the `reason` of `mobility/state` and as a warning of `mobility/controller` and of
  their joints on `mobility/diagnostics`, as `fl: no feedback for 0.4 s`. This replaces the earlier rule that held the
  whole drive stopped until the operator armed it again: a driver sees a wheel drop out, and the rover keeps going on
  the rest. With `remote: true` the one enable also goes false while any wheel is stale, because the loops elsewhere
  take a single flag.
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

## See the health

`mobility_health` shows, for debugging, whether data comes from all four wheels and commands go to all four. It
listens only, so it runs beside any target.

```bash
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health   # beside a running stack
ros2 launch rover_drive_control mobility_nodes.launch.py health:=true             # with the drive nodes
ros2 topic echo /mobility/health                                                  # or: rover ros2 topic echo ...
```

`mobility/health` is a `DiagnosticArray`. Its first status, `mobility/health`, is the whole drive: level, `state`
and a reason in words. One status per wheel follows (`mobility/health/fl`, `fr`, `bl`, `br`) with the age (s) and
rate (Hz) of the wheel's feedback and of its effort command. Each of the two is `ok`, `missing` (steer or drive is
absent), `stale` (it came, then stopped) or `never_seen`.

| State | Level | Reads as |
|---|---|---|
| `ok` | ok | all wheels send data and receive commands |
| `wheel_silent` | error | no data coming from wheel fl, while the others answer |
| `commands_lost` | error | commands not reaching the wheels: setpoints and effort flow, and no feedback comes back |
| `no_feedback` | error | no data coming from any wheel, and the commands stopped too: look upstream |
| `no_setpoints`, `no_commands` | error | `swerve_kinematics` or `wheel_controller` goes quiet, or drops a wheel from the effort |
| `estop` | warn | the e-stop holds or cuts the wheels on purpose |
| `cmd_vel_silent` | warn | `cmd_vel` stopped while its last command asked for motion |
| `idle` | ok | `cmd_vel` is quiet after a zero, or still to come |

When several apply, their reasons are joined, so the upstream cause shows beside the symptom. Timeouts and the rate
window are in `config/health.yaml`.

## Settings

Every value is in `config/`, and a node started without its file stops and names the missing parameter. A target's
file, such as `rover_fakes/config/mock.yaml`, is loaded after these. Speeds and angle limits are in
`rover_description/config/rover_limits.yaml`. Topic names are in `config/names.yaml` and `contract.yaml`.
