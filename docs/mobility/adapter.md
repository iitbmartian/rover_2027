# Adapter

An adapter connects the controller to one target: the real rover, Gazebo, Unity or the mock. It has two halves that
share the joint mapping. The command half takes `mobility/effort_cmd` and drives the actuators. The feedback half
publishes `mobility/wheel_feedback` and `mobility/joint_states` from the target's sensors. The shared part is in
`rover_drive_adapter_kit`. The real rover's halves are `drive_actuator` (`rover_actuators`) and `drive_sensor` (`rover_sensors`).

## Command half: effort to duty

![An effort older than effort_timeout gives zero for its joint. Every joint is zero while stopping, on a brake without hold, or unless every wheel board is healthy. The effort passes a hysteresis and is rescaled into a duty, published with the applied effort.](diagrams/adapter-send.svg)

- A joint's effort older than `effort_timeout` (0.25 s) counts as zero, so a dead controller stops the wheels.
- The send is zero for every joint in three cases: the node is stopping, a brake is on while `brake_hold` is false,
  or `BoardStop` blocks. `BoardStop` blocks unless every wheel board (fr, fl, br, bl) is healthy in a `can/health` report
  younger than `health_timeout` (2.0 s). The log says `drive stopped: wheel board not healthy: fl`.
- With `brake_hold` true the controller's braking effort passes during a brake, so the motors hold the wheels (against an
  obstruction they keep pushing: off on the real rover). The brake is software only and does not cut power.
- The hysteresis turns a joint on from an effort of 0.01 and off below 0.005, so a noisy small effort does not flip
  between zero and the deadband duty.
- The rescale puts a non-zero effort in the range from `deadband` to `max_duty`: `sign * (deadband + (max_duty - deadband) * |u|)`.
  The smallest effort starts at the duty that overcomes static friction, and an effort of 1 gives `max_duty`.
  The deadband applies to all eight joints, steering included, and a joint can set its own as `joints.<joint>.deadband`.
- The send follows each effort, at least `min_send_interval` (8 ms) apart, and repeats the last effort every
  `update_rate` (100 Hz) once none arrived for `repeat_after` (20 ms). An engaging brake is sent at once.
- Every send also publishes the effort that went to the motors on `mobility/applied_effort`, for the feedback half.

| Key (`real_drive.yaml`) | Value | Meaning |
|---|---|---|
| `effort_timeout` | 0.25 s | an older effort counts as zero |
| `max_duty` | 0.9 | duty at an effort of 1 |
| `deadband` | 0.05 | duty at the smallest effort |
| `start_effort`, `stop_effort` | 0.01, 0.005 | hysteresis of the duty |
| `brake_hold` | false on the real rover | pass the braking effort during a brake |
| `require_health`, `health_timeout` | true, 2.0 s (`board_health.yaml`) | block unless all four boards are healthy |
| `backend` | `elec` | `dryrun` only logs the commands |

## Feedback half: frame to feedback

![A wheel board frame becomes wheel_state, is checked for its stamp, tracked, checked for board health and plausibility, and published when all four wheels are new or after feedback_max_wait.](diagrams/feedback-path.svg)

- A board sends its drive speed and steering angle every 20 ms. `wheel_sensor` publishes each frame as
  `hw/drive/wheel_state`, with its flags and currents. A value that is not known is `NaN`.
- `drive_sensor` drops a sample whose stamp is more than `max_stamp_offset` (0.5 s) from the node clock and counts it.
- It integrates the drive speed into a wheel angle. The angle holds across a gap longer than `source_timeout` (0.15 s).
  The steering rate comes from the angle over `steer_rate_window` (40 ms).
- A wheel's values count only while its board is ready (flag `READY`) and healthy in `can/health`. A drive speed beyond the
  plausible limit is left out too. A value that is left out is missing from the feedback, and the controller sees that
  joint as stale after `feedback_timeout`.
- A set is published as soon as every wheel has new data. Without a complete set the timer publishes what is fresh
  after `feedback_max_wait` (0.06 s).
- The feedback carries the effort `drive_actuator` last said it sent, and `NaN` without it.

The simulators publish the same two topics from their own sensors. The controller does not tell them apart.

Files and the frame layout: [rover_actuators](../../src/hardware/rover_actuators/README.md),
[rover_sensors](../../src/hardware/rover_sensors/README.md), [CAN frames](../can/frames.md).
