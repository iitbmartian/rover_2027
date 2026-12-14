# Safety and e-stop

The e-stop of the rover is software. It is a message on `safety/estop` that the drive follows. It does not cut motor power.
The latch is documented in [rover_safety](../../src/controls/safety/rover_safety/README.md). This page covers what the
mobility nodes do with it, with stale data, and with silent inputs.

![A stop request locks the mux and the kinematics, and the controller brakes or cuts the effort. A release is refused inside the hold-off](diagrams/estop-brake.svg)

*The e-stop and brake sequence, from a stop request to a release. Software only. A brake also resets the park supervisor of the dynamic mode.*

## The e-stop

| Part | Behaviour |
|---|---|
| `estop` node | Starts released. A stop request engages at once and publishes `safety/estop` true. A release request is refused when it comes less than `holdoff` (0.7 s) after the previous request. It publishes at 2 Hz and at each change. |
| `twist_mux` | `safety/estop` is a lock with priority 255: no `cmd_vel` passes while it is true. |
| `swerve_kinematics` | The command gate closes and the ramped motion resets to zero. |
| `wheel_controller` | Judges the drive state below. |
| Drive adapter | Follows `safety/estop` as well. See its package. |

A node that follows `safety/estop` counts `estop_timeout` (1.5 s, `configs/mobility/estop_timeout.yaml`) of silence as a stop, so a
dead or frozen `estop` node stops the wheels. The age runs on wall time, also on simulated time.

## Drive state

`wheel_controller` publishes the state on `mobility/state` (`rover_msgs/DriveState`).

| State | When | Effort |
|---|---|---|
| `init` | before the first judgement | zero |
| `running` | no e-stop, some joint has fresh feedback, setpoints are fresh | from the loops; a wheel with stale feedback gets zero alone |
| `braking` | e-stop, `estop_brake` on, some joint has fresh feedback | the loops hold the wheels still: steering where it is, wheel speed zero |
| `estop` | e-stop and no braking possible (`estop_brake` off, or no fresh feedback) | zero |
| `braking_stale` | setpoints are stale after having been fresh, `stale_brake` on, `remote` off | the loops hold the wheels still |
| `setpoints_stale` | setpoints stale and not braking (never had any, `stale_brake` off, or `remote`) | zero |
| `feedback_stale` | no joint has fresh feedback | zero |

The order of the judgement is: e-stop first, then feedback, then setpoints. The reason text of the message names the cause and
the wheels with stale feedback, as `fl: no feedback for 0.4 s`.

## After a release

The drive waits for a zero command so a stick held through the stop does not drive. A zero in the first `release_settle`
(0.2 s) after the release does not count, because a teleop that has not heard the release still sends the zero of the stop.
Only a zero ends the wait, however long after the release it comes. The wait is shared by all senders, since `cmd_vel` does not
name its sender. `rover_nav2` sends a zero itself after each release.

## Stale data

| Input | Limit | Parameter | Behaviour |
|---|---|---|---|
| `cmd_vel`, `steer_rate_cmd` | 0.5 s | `command_timeout` | counts as zero; `mobility/cmd_vel` warns if the last command asked for motion |
| Wheel setpoints | 0.3 s | `setpoint_timeout` | `braking_stale` or `setpoints_stale` |
| Feedback of a joint | 0.2 s | `feedback_timeout` | per wheel: zero effort and reset loops for that wheel, others continue; the wheel runs again from a fresh integrator when its feedback is fresh |
| `safety/estop` | 1.5 s | `estop_timeout` | counts as engaged |
| Effort command, seen by the adapter | set by the adapter | see the adapter package | outside mobility |

A wheel that never reported is not logged as lost: the drive state and `mobility_health` name it. A stale steering joint also
stops the drive loop of its wheel, which needs the steering angle. A stale drive joint leaves its steering loop running.

## Dynamic mode and the e-stop

With `control_mode: dynamic` the add-ons run only in the `running` state. In a braking state the plain loops hold the wheels.

On an e-stop, in `braking_stale` and when the drive returns to `running`, `wheel_controller` resets the dynamic mode. The loops and
observers start fresh, the slope term starts from zero, and the park supervisor drops its alarm and retreat, so no park retreat
survives a stop. After a release nothing moves until a drive command arrives (see above), and only a new parked alarm raises a new
retreat. The guard keeps its heat. The park retreat itself is described in [park-retreat-and-guard](park-retreat-and-guard.md).

## Remote loops

With `remote: true` (Unity in `setpoint` mode) the loops run elsewhere and `wheel_controller` publishes the gains on
`mobility/controller_config` and an enable on `mobility/controller_enable`. The enable is true while running and while braking
on an e-stop, and false otherwise and while any wheel is stale. When a brake ends it drops for `remote_reset_time` (0.1 s) so the
loops elsewhere reset their integrators. `braking_stale` does not occur with `remote: true`.

## On shutdown

`wheel_controller` sends a zero effort (or enable false) when its process exits. `autotune` sends zero setpoints. `mobility_health`
and `wheel_odometry` command nothing.
