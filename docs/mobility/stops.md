# Stops and timeouts

The brake is software only: it stops the commands over the network and cuts the effort of the motors, but it does not
cut motor power. Each node that moves the rover follows it on its own and also treats silence as a stop.

**Why the brake and not an e-stop that holds.** The old e-stop kept the loops running to hold the wheels on their last
setpoints. Against a physical obstruction the loop kept pushing, and a motor burned. On the real rover
(`configs/mobility/targets/real_drive.yaml`) `brake_hold` is false in the controller and in the adapter: a brake sends
**zero effort and zero duty on all eight motors** (state `brake_cut`). Anything that notices a fault should ask for the brake.
The auto tuner does so on every abort.

| Follower | On a brake |
|---|---|
| `teleop` | sends zero all the time; a press asks the `brake` node of `rover_safety` (`safety/brake_request`) |
| `twist_mux` | blocks every `cmd_vel` input (the lock has priority 255 and never ages) |
| `swerve_kinematics` | closes its gate and clears its ramp, so the wanted motion is zero |
| `wheel_controller` | `brake_cut`: zero effort, with `brake_hold: false` or when no wheel has fresh feedback. `braking` (loops hold the wheels) only with `brake_hold: true` |
| `drive_actuator` | zero duty, or the controller's braking effort only with `brake_hold: true` |
| `autotune` | asks for the brake on any abort, and aborts when it sees one |

After a release the drive waits for a zero command, so a stick held through the stop does not drive. The `brake` node
refuses a release within `holdoff` of the last request. It starts released, also after a restart. A follower keeps the last
state it heard: a dead `brake` node leaves the state as it was, so the brake does not time out into a release.

## What else stops a wheel

| Silence or fault | Limit | Result |
|---|---|---|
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
