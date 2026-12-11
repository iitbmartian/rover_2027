# Stops and timeouts

The e-stop is software only: it stops the commands over the network and does not cut motor power. Each node that moves
the rover follows it on its own and also treats silence as a stop.

![A press asks the estop node, which publishes safety/estop. twist_mux blocks cmd_vel, swerve_kinematics closes its gate and clears its ramp, wheel_controller brakes or cuts the effort, drive_actuator passes the braking effort or zero, and teleop sends zero.](diagrams/estop-followers.svg)

| Follower | On an e-stop |
|---|---|
| `teleop` | sends zero all the time; a press only asks `rover_safety` |
| `twist_mux` | blocks every `cmd_vel` input (the lock has priority 255 and never ages) |
| `swerve_kinematics` | closes its gate and clears its ramp, so the wanted motion is zero |
| `wheel_controller` | `braking`: the loops hold the wheels on the stopped setpoints. `estop`: zero effort, when no wheel has fresh feedback or `estop_brake` is off |
| `drive_actuator` | passes the braking effort, or zero when `estop_brake` is off |

After a release the drive waits for a zero command, so a stick held through the stop does not drive. The estop node refuses a
release within `holdoff` (0.7 s) of the last request. It starts released, also after a restart.

## What else stops a wheel

| Silence or fault | Limit | Result |
|---|---|---|
| `safety/estop` silent | `estop_timeout` 1.5 s, wall time | counts as an e-stop, in the three drive nodes |
| `cmd_vel` silent | `command_timeout` 0.5 s | counts as zero; `mobility/cmd_vel` warns when it asked for motion |
| an input of `twist_mux` silent | 0.5 s | the next source takes over |
| `joy` silent | `joy_timeout` 0.5 s | the teleop brakes to zero |
| wheel setpoints silent | `setpoint_timeout` 0.3 s | `braking_stale` (held still), or `setpoints_stale` before the first |
| a joint's feedback old | `feedback_timeout` 0.2 s | zero effort for that joint and its loop reset; no wheel fresh gives `feedback_stale` |
| an effort silent | `effort_timeout` 0.25 s | the adapter uses zero for that joint |
| a wheel board not healthy | `health_timeout` 2.0 s | `drive_actuator` sends zero duty for every joint |
| no motors frame at the board | 0.2 s | the board stops both motors (`configs/can/classes/wheel.yaml`) |

Where each value is set: [README](README.md#where-a-value-lives). The states and their reasons:
[SAFETY](../../src/controls/mobility/rover_drive_control/docs/SAFETY.md), [HEALTH](../../src/controls/mobility/rover_drive_control/docs/HEALTH.md).
A killed process or lost power sends nothing: the board's own timeout is the last guard.
