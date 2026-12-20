# Control

Official: <https://docs.odriverobotics.com/v/0.6.11/manual/control.html>,
<https://docs.odriverobotics.com/v/0.6.11/manual/endstops.html> and
<https://docs.odriverobotics.com/v/0.6.11/guides/tuning.html>

## Loops

```text
position error * pos_gain + velocity feed forward  -> velocity setpoint, up to vel_limit
velocity error * vel_gain + integrator             -> torque, up to current_soft_max
torque / torque_constant                           -> current
```

## Modes

| Control mode | Value | Setpoint |
|---|---|---|
| `TORQUE_CONTROL` | 1 | Nm |
| `VELOCITY_CONTROL` | 2 | turn/s |
| `POSITION_CONTROL` | 3 | turn |

| Input mode | Value | Goes with | Use |
|---|---|---|---|
| `PASSTHROUGH` | 1 | every mode | the host makes a smooth setpoint at a steady rate |
| `VEL_RAMP` | 2 | velocity | limits the acceleration with `controller.config.vel_ramp_rate` |
| `POS_FILTER` | 3 | position | smooths setpoints sent in steps; set `input_filter_bandwidth` near the rate of the setpoints in Hz |
| `TRAP_TRAJ` | 5 | position | one far target: the ODrive plans the move with `trap_traj.config.vel_limit`, `accel_limit`, `decel_limit` |

| Job | Choice |
|---|---|
| stick that sets a speed | velocity with `VEL_RAMP`, or `PASSTHROUGH` with ramps in the host |
| small steps from a button | position with `POS_FILTER`, or `TRAP_TRAJ` for larger steps |
| stream of IK targets | position with `PASSTHROUGH` and velocity feed forward, or `POS_FILTER` |

**Switching to position mode with an old setpoint makes the joint jump to it. Send the present position first.** A
velocity setpoint of 0 holds the speed at zero and may creep under load. A position setpoint holds the place.

## Gear ratio

With the onboard encoder the ODrive counts motor turns. For a reduction of N motor turns per joint turn:

```text
motor turns  = sign * joint_rad * N / (2 pi) + zero_turns
motor turn/s = sign * joint_rad_per_s * N / (2 pi)
joint torque = motor torque * N * efficiency
```

`vel_limit` and the trajectory limits are in motor turns as well. Keep the conversion in one place, in the host.

## Zero of the joint

| Way | Set | Holds when |
|---|---|---|
| relative to the start | the default | the host only needs relative motion |
| known start pose | `pos_vel_mapper.config`: `offset`, `offset_valid`, `approx_init_pos`, `approx_init_pos_valid`, and `absolute_setpoints` | the axis always starts within half an encoder turn of the same place |
| end switch on the ODrive | `min_endstop.config`, then state `HOMING` (11) | a switch is wired to a GPIO of the S1 |
| reference from outside | Set_Absolute_Position, or a write to `axis0.pos_estimate` | the host knows the angle from a switch, a mark or a person |
| encoder on the joint | a second absolute encoder as `load_encoder` | the joint turns less than one encoder turn |

- Half an encoder turn at the motor is 180 / N degrees at the joint. With N = 100 the start pose has to repeat within
  1.8 degrees.
- A write of the position moves the setpoint with it, so the joint stays still. It also turns `absolute_setpoints` on.
- With `controller.config.absolute_setpoints` the ODrive refuses position control after each restart until the zero is
  known. This keeps a joint with an unknown angle from moving to a wrong place.

## Homing on an end switch

Only `min_endstop` homes. The axis moves at `controller.config.homing_speed` in the negative direction until the switch
closes, takes `min_endstop.config.offset` as its position, moves to 0 and goes to `IDLE`. **`IDLE` lets a loaded joint
fall: support it, or home from the host and stay in closed loop.** Set `vel_ramp_rate` and the `trap_traj` limits first.
Test each switch by hand and read `min_endstop.state`. In closed loop an enabled end switch disarms the axis with
`ESTOP_REQUESTED`, which also drops the joint.

## Limits

| Parameter | Effect |
|---|---|
| `controller.config.vel_limit` | largest speed |
| `controller.config.vel_limit_tolerance` | the speed above this multiple of it disarms with `VELOCITY_LIMIT_VIOLATION` |
| `config.motor.current_soft_max` | largest current of the controller |
| `config.motor.current_hard_max` | a current above it disarms; leave a margin of up to 40% |
| `config.torque_soft_min`, `config.torque_soft_max` | range of the torque |

The host owns the angle limits of the joint and refuses a target outside them. On a joint under load, set limits that
bend before they trip: every trip ends in `IDLE`.

## Tuning

**A gain that is too high makes the joint shake with full torque. Start with a low `current_soft_max`, the arm
supported and the power stop in reach.**

1. Velocity mode, `vel_integrator_gain` 0. Raise `vel_gain` by 30% at a time until it vibrates, then halve it.
2. Position mode. Raise `pos_gain` by 30% at a time until a step overshoots, then go back until it does not.
3. Raise `vel_integrator_gain` until it overshoots, then halve it. The value of `vel_gain` is a good start. A joint
   under gravity needs the integrator to reach its target.

Tune at the pose with the largest inertia and test at the others. Gravity can be fed forward as torque in
Set_Input_Pos and Set_Input_Vel. Save the gains.
