# Drive safety

- Zero effort when the setpoints are old, and on every joint when `mobility/joint_states` is old. The drive runs
  whenever the brake is released and the inputs are fresh.
- On brake the wheels are held still with the motors (state `braking`, `brake_hold`). Without `joint_states`,
  or with `brake_hold: false`, the effort is cut instead (state `brake_cut`).
- With `remote: true` (the loops run elsewhere, as in Unity) the same states apply. `mobility/controller_enable` is true while running
  and while braking, and false in every other state, so the loops elsewhere hold the wheels on the stopped
  setpoints of `swerve_kinematics` during a brake and cut the effort when braking is not possible.
- After a brake release the rover waits for a zero command, so a stick held through the stop does not drive.
  A zero in the first `release_settle` seconds does not count: a teleop that has not heard the release yet still
  sends the zero of the stop, and its held stick follows. Only a zero ends the wait, however long after the release
  the first command comes, so a program that drives sends one zero first. The wait is one for the whole drive:
  `cmd_vel` does not name its sender, so a zero from any of them ends it.
  Nav2 sends no zero itself: `goal_cancel` of `rover_nav2` sends one after each release.
- If the setpoints go stale while the feedback is fresh (the kinematics node died), the wheels are held still like on a
  brake (state `braking_stale`, `stale_brake`). Not with `remote: true`, and never before the first setpoint came.
- With `remote: true` the enable is dropped for `remote_reset_time` when a brake ends, so the loops elsewhere reset
  their integrators like the local ones do. They keep them when braking starts, since cutting the loops there
  would drop the brake.
- The only feedback is `mobility/joint_states`. The joint side publishes it only while all four steering joints are
  fresh, and leaves out a drive joint that is not fresh. With no message for `feedback_timeout` (0.2 s, 0.5 s on the rover) every joint
  gets zero effort and the state is `feedback_stale`, reason `no_joint_states`. When messages come again the loops
  stay off until the drive setpoints have been at rest once (`rest_speed`), so a held stick does not drive off.
  Why the joint states stopped is in `mobility/joint_health`, which this package does not read.
- A drive joint missing from a message that came has no speed to follow: its speed loop runs on the feed forward of
  its setpoint alone, and the rover keeps driving. The joint is named in the `reason` of `mobility/state` and as a
  warning of `mobility/controller` and of the joint on `mobility/diagnostics`, as
  `fl_drive: no speed, feed forward only`.
- The brake is software only.

## Timeouts

Only a person engages the brake. `swerve_kinematics`, `wheel_controller` here keep the last `safety/brake` state they heard. A silent or dead `brake` node leaves that state as
it is. Before the first message the brake counts as released. The stops on old input below end by themselves.

A `cmd_vel` silent for `command_timeout` counts as zero. When its last command asked for motion, `mobility/cmd_vel` on
`mobility/diagnostics` warns. A zero before the silence is a normal stop and stays ok.
