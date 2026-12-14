# Drive safety

- Zero effort when the setpoints are old, and for every wheel whose feedback is old. The drive runs
  whenever the e-stop is released and the inputs are fresh.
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
  their joints on `mobility/diagnostics`, as `fl: no feedback for 0.4 s`.
  With `remote: true` the one enable also goes false while any wheel is stale, because the loops elsewhere
  take a single flag.
- With `control_mode: dynamic` the add-ons run only while `running`. An e-stop, `braking_stale` and the return to `running` reset the
  dynamic mode, including the park supervisor, so a park retreat never survives a stop and after a release nothing moves until a
  drive command arrives and a new parked alarm comes. The guard keeps its heat.
- The e-stop is software only.

## Timeouts

`estop_timeout` (1.5 s, one file: `configs/mobility/estop_timeout.yaml`) of `swerve_kinematics` and `wheel_controller` here, and of `drive_actuator` in
`rover_actuators`: that long without a `safety/estop` message counts as an e-stop, so a dead or frozen `estop` node
stops the wheels. The age is wall time, also on simulated time. The arm nodes of `rover_actuators` have the same
setting in `arm.yaml`.

A `cmd_vel` silent for `command_timeout` counts as zero. When its last command asked for motion, `mobility/cmd_vel` on
`mobility/diagnostics` warns. A zero before the silence is a normal stop and stays ok.
