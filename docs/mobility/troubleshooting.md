# A wheel does not move

Read the state and its reason first, then follow the signals in order.

```bash
ros2 topic echo /mobility/state          # state, brake, steering mode, reason
ros2 topic echo /mobility/health         # one row per wheel: feedback and command, age, rate
ros2 topic echo /mobility/diagnostics    # the loops, and mobility/cmd_vel when cmd_vel went silent
```

![The state or reason on mobility/state leads to the node or file that holds the cause. Running leads through cmd_vel, effort_cmd, hw/drive/duty and the board.](diagrams/why-no-motion.svg)

| State or reason | Meaning | Check |
|---|---|---|
| `brake_cut`, `braking` | the brake is on | release it. The drive then waits for one zero command before it moves |
| `feedback_stale` | no wheel has fresh feedback | `ros2 topic hz /mobility/wheel_feedback`; `can/health`; the `READY` flag of `hw/drive/wheel_state` |
| `setpoints_stale`, `braking_stale` | no fresh `mobility/wheel_setpoints` | is `swerve_kinematics` running and publishing |
| `running`, a wheel named, as `fl: no feedback for 0.4 s` | that wheel's feedback is old, the others drive | that board, its cable, its flags |
| `running`, `mobility/cmd_vel` warns | `cmd_vel` is silent | teleop, the dead man, the inputs of `twist_mux` |
| `running`, `mobility/effort_cmd` is non-zero, `hw/drive/duty` is zero | the adapter blocks | log `drive stopped: wheel board not healthy: fl`; `can/health` |
| `running`, the duty is non-zero, the wheel stays | past the software | motor power, the board's `invert`, the wiring |

## A wheel that keeps turning after the command stops

The setpoint is zero, so the cause is in the loop's own state. Read `drive_velocity` of that wheel on
`mobility/wheel_feedback` against its real speed. A speed that reads too small, zero, or with the wrong sign keeps the
integral at its limit. The bench check and what each reading means:
[drive_parameters](../hardware/drive_parameters.md#8-a-wheel-that-keeps-moving-after-the-command-stops-effort-stuck-near-03).
The integral is explained in [wheel-loops](wheel-loops.md#the-integral).

## A wheel does not reach the speed

The effort is about `kv` times the speed (0.19 duty per rad/s, so 0.76 at 0.6 m/s on the real rover's calibration). The
drive motor reaches 0.79 m/s with no load, so a loaded wheel at full stick sits near the top of the range.
Effort pinned near 1 with a low speed points to load, or to a feedback that reads too small.
