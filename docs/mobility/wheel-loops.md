# Wheel loops

`wheel_controller` runs eight loops, a steering angle loop and a drive speed loop for each wheel. Its output is an effort
from -1 to 1 for each joint. On the real rover that is a duty, in a simulator a motor model turns it into torque.

![Each step: list the joints with old feedback, judge the drive state, then zero effort, hold the stopped setpoints, or follow the setpoints, and publish the effort.](diagrams/loop-step.svg)

The step runs every 10 ms, or on each feedback message with `sync_to_feedback`. The state is chosen as in the
[drive state](../../src/controls/mobility/rover_drive_control/README.md#drive-state) chart. An e-stop gives `braking` when
some wheel has fresh feedback, and `estop` otherwise. No wheel with fresh feedback gives `feedback_stale`. Old setpoints give
`braking_stale` or `setpoints_stale`. Everything else is `running`. A braking state holds the wheels still with
the motors. The rules and their reasons are in [SAFETY](../../src/controls/mobility/rover_drive_control/docs/SAFETY.md).

## One wheel

![The steering loop, then the drive target scaled by the cosine of the steering error, then the drive loop. Old feedback gives zero effort for its joint, and a steering joint that is old stops both.](diagrams/wheel-loops.svg)

- Feedback is judged per joint. A joint with feedback older than `feedback_timeout` (0.2 s) gets zero effort and a reset
  loop, and runs again from a fresh integrator when its feedback is fresh. The other wheels keep running.
- A steering joint that is old also stops the drive loop of its wheel, which needs the angle. An old drive joint leaves
  its steering loop running.
- `cos_scaling` multiplies the drive target by the cosine of the steering error, never below zero, so a wheel that is
  still turning does not push.
- `steer_release` above 0 lets a parked wheel roll free while it steers more than that. It is 0.0 (off).

## One loop

![Feedforward, error, derivative, proportional and integral terms, the integral clamp, the sum and its clamp.](diagrams/pid-terms.svg)

```
u = kv*sp + ks*sign(sp) + kr*d(sp)/dt + kp*e + I - kd*d(measurement)/dt
```

The derivative acts on the measurement, so a setpoint step gives no kick. The error of a steering loop is wrapped to
plus or minus pi, and an error under `deadzone` counts as zero.

### The integral

`I` grows by `ki * e * dt`. It does not grow while that would push an output that is already saturated further, and it is
clamped to `i_limit`. While the setpoint is near zero (under `zero_setpoint_eps`) and `hold_i_limit` is set, it is clamped
to `hold_i_limit` instead, so a parked wheel brakes against a slope with a bounded effort.

The clamp does not reset the integral. It only cuts it down to the limit, and from there it unwinds only by `ki` times the
error, which is the measured speed of a parked wheel. A drive speed that reads zero or has the wrong sign therefore
leaves the effort standing at the limit, and the wheel keeps turning. With `hold_i_limit` 0.0 the integral is cleared
the moment the setpoint is zero. How to tell a wrong sign from a wrong scale on the bench: [drive_parameters](../hardware/drive_parameters.md#8-a-wheel-that-keeps-moving-after-the-command-stops-effort-stuck-near-03).

## Gains

Gains are duty per rad (steering) or per rad/s (drive). `loops.yaml` has the base values, a target's file overrides them.

| Loop | Base, `loops.yaml` | Real rover, `real_drive.yaml` |
|---|---|---|
| steering | `kp` 14.7, `ki` 4.9, `kd` 0.49, `i_limit` 0.3, `deadzone` 0.002 | `kp` 2.5, `ki` 0.8, `kd` 0.05, `deadzone` 0.0873 |
| drive | `kp` 0.3, `ki` 1.0, `kv` 0.19, `ks` 0.016, `i_limit` 0.5, `hold_i_limit` 0.3 | `kp` 0.05, `ki` 0.3, `ks` 0.0, `hold_i_limit` 0.0 |

One joint can override any gain, as `fl_drive.kp`. With `gain_changes: true` a gain may change while running, checked like a
start value and applied without a jump. Why these values, and how to recalculate them: [drive_parameters](../hardware/drive_parameters.md).

Other options of a loop are off by default: the 2-DOF reference, the friction push and the Smith predictor.
