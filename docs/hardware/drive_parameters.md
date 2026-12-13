# Drive parameters: what each one does and how to tune it

A look up for the drive's loops, limits, dynamic mode and auto tuner. Where a value lives: `configs/mobility/`. Every
value is read from a file and a missing one stops the node, so a name below is also the key to set. The effort of a loop
is a PWM duty in [-1, 1]. Units: drive loops rad/s of the wheel, steering loops rad of the steering axis.

How to try a change: `ros2 param set /wheel_controller drive.kp 0.3` works with `gain_changes: true` and takes effect
without a jump. Without it, edit the file and restart.

## 0. Read before the first test on the rover

**What went wrong.** The steering gains of `loops.yaml` (`kp` 14.7, `ki` 4.9, `kd` 0.49) were scaled from the old simulated
motor to keep its loop bandwidth. That is right in simulation, where the feedback has no delay. The real chain (20 Hz
wheel data, CAN) has about 100 ms. On the model of the real steering motor (1.63 rad/s per unit duty) these gains are
**unstable from about 50 ms of delay** (peak sensitivity 9 at 30 ms, unbounded from 50 ms). The steering oscillates around its
angle. The adapter makes it worse: any effort of 0.01 or more becomes a duty of at least 0.059 (about 0.1 rad/s), which
overshoots the PID's old 0.7 deg deadzone, so even good gains hunt there. This is the likely cause of a steering motor that
overheated on the bench.

**What the motor saw (model, 1.9 ohm assumed).**

| Steering gains | Peak | RMS | Result |
|---|---|---|---|
| committed (`kp` 14.7), deadzone 0.4 deg | 17 A | 6.1 A, 2.4 times the 2.5 A rating | keeps oscillating, heat limit reached in about 10 s |
| committed, deadzone 5 deg | 19 A on the first swing | 0 A once parked | oscillation hidden, gains still unstable |
| `kp` 2.5, `ki` 0.8, `kd` 0.05, deadzone 5 deg | 4.6 A | 1.0 A | settles in two swings |

**Nothing protects the steering motor.** Classic mode has no current guard, `steer_guard` is off, the adapter caps duty at 0.9
and has no current limit, and the board current scales are not filled in (`to_be_confirmed`), so the current cannot even
be read. The steering motor's stall current and the driver's current limit are not measured.

**Before any test with the wheels powered:**

1. The real rover's steering gains are now `kp` 2.5, `ki` 0.8, `kd` 0.05 in `configs/mobility/targets/real_drive.yaml` (stable on
   the model up to 150 ms of delay; **not yet tried on the rover**). Do not use the `loops.yaml` steering gains on the
   rover. Measure the real loop delay and recalculate as `configs/mobility/targets/README.md` says.
2. Do not start the auto tuner on the real rover before the gains above are checked: it excites the wheel through the running loops.
3. Wheels off the ground, and a bench supply with a current limit of 3 A on the steering motor if you can. **The brake is not
   a power cut**, but with `brake_hold: false` (the controller and the adapter, set in `real_drive.yaml`) it cuts the effort
   of every motor. Do not turn `brake_hold` on for the rover: held wheels push on against an obstruction, which burned a
   motor. Use the brake at the first doubt, keep a real power switch for the motors within reach, and check that the
   `brake` node is running.
4. Stop at the first sign of hunting. A steering motor at standstill that buzzes or twitches is drawing current.
5. The real-rover steering deadzone is 5 deg (`real_drive.yaml`): it stops a parked wheel from correcting inside it. It
   hides hunting, it does not fix the gains, and it accepts a steering error of up to 5 deg.
6. A single wheel is blocked by the board health gate (`require_health`); see the open questions in section 5.

## 1. The loop gains (`nodes/loops.yaml`, groups `steer`, `drive`, or one joint such as `fl_drive`)

A loop is `u = kv*sp + ks*sign(sp) + kr*d(sp)/dt + P + I + D`. The feedforward terms (kv, ks, kr) do most of the work
and come from the motor. P, I and D correct what the feedforward misses.

| Key | Controls | Raise it and | Lower it and | Now (steer / drive) |
|---|---|---|---|---|
| `kp` | duty per error | faster, stiffer, then oscillation or chatter | sluggish, a larger steady error | 14.7 / 0.3 |
| `ki` | duty per error and second | removes the steady error faster, then overshoot and hunting | a slow creep to target | 4.9 / 1.0 |
| `kd` | duty per rate of the measurement | damps overshoot, then amplifies noise | more overshoot | 0.49 / 0 |
| `kv` | duty per unit of setpoint, 1 / no load speed | the loop leads, less work for P and I | the loop lags the setpoint | 0 / 0.19 |
| `kr` | duty per rad/s of setpoint rate (steering) | steering leads a moving target | steering lags a ramp | 0.61 / 0 |
| `ks` | duty to break static friction, times sign(setpoint) | starts moving without a kick | wheel sticks at low speed | 0 / 0.016 |
| `i_limit` | largest integral, duty | holds heavier loads, then slow recovery | cannot hold a slope | 0.3 / 0.5 |
| `hold_i_limit` | largest integral at zero setpoint | a parked wheel brakes harder on a slope | the rover creeps downhill | none / 0.3 (real rover: 0, section 8) |
| `d_filter_tau` | s, low pass of the D term | smoother D, more lag | noisier D | 0.01 / 0.02 |
| `deadzone` | error counted as zero | quiet on target | hunts between encoder counts | 0.002 / 0 |
| `slew_rate` | largest duty change per second, 0 off | gentler effort | abrupt effort | 0 / 0 |
| `out_limit` | largest duty | more torque | less torque | 1 / 1 |
| `zero_setpoint_eps` | setpoint counted as zero for `ks` and `hold_i_limit` | | | 0.001 |
| `ref_delay`, `ref_tau` | the error is taken from the setpoint delayed and lagged (2-DOF) by what the feedforward can do | no integral windup on ramps | | 0, set by the tuner |
| `kf`, `kf_band` | friction push towards the target outside the band | finishes the last bit of a move, a limit cycle with delay | | 0 (off) |
| `sp_k`, `sp_tau`, `sp_delay` | Smith predictor of a delayed speed loop | stable gains with a slow link | | 0 (off) |

Order to tune by hand: check kv and kr first (move at a steady speed, the error should be small with `kp` 0), then
`kp` up to just before oscillation and back off by a third, then `ki`, `kd` last and only for steering. Set `ks` from the
smallest duty that moves the wheel. The auto tuner does this on the model.

Loop level keys: `update_rate` Hz of the loops; `feedback_timeout` s before a wheel's feedback is old (its loop is cut);
`setpoint_timeout` s before setpoints are old (the wheels are held, `stale_brake`); `brake_hold` hold the wheels on a
brake (off on the real rover); `cos_scaling` drive target times cos(steering error), so a wheel does not push before it points right;
`steer_release` rad of steering error above which a parked wheel rolls free; `control_mode` `classic` or `dynamic`;
`gain_changes` allow gain changes while running.

## 2. Limits and ramps

| Key (file) | Controls | Now |
|---|---|---|
| `max_speed` (`limits.yaml`) | top speed, m/s; the drive reaches 0.79 with no load | 0.6 |
| `max_yaw_rate`, `max_spin_rate` | turning rates, rad/s | 1.0, 0.785 |
| `min_turn_radius` | m, tightest ackermann turn | 0.8 |
| `steer_limit` | rad, steering range | 1.571 |
| `max_wheel_turn_rate` (`steering.yaml`) | how fast a steering setpoint may move, rad/s; the axis turns 1.63 at most | 1.0 |
| `crab_lateral_snap` (`steering.yaml`) | crab: less forward than this part of the sideways speed counts as exactly sideways (section 9) | 0.1 |
| `speed_ramp_time`, `steer_ramp_time` | s from standstill to top speed, lock to lock | 1.2, 0.8 |

A target's file may only lower a limit. Lower `max_speed` first on a new surface.

## 3. Dynamic mode (`nodes/dynamic.yaml`, used with `control_mode: dynamic`)

`parts.*` turn each add-on on or off: `slope_term`, `steer_observer`, `drive_observer` (off), `slip`, `guard` (the safety filter on the drives), `steer_guard` (the same filter on the steering joints, off, see section 6).

| Key | Controls | Effect of a change |
|---|---|---|
| `slope_term.k_slope` | duty per unit sin(slope): the weight of a quarter rover over the stall torque | too high pushes uphill too hard, too low lets the rover sag; the parked calibration refines it |
| `slope_term.max_duty`, `rate_limit`, `deadband` | largest slope duty, its slew per second, slopes below it ignored | limits how hard a wrong tilt can push |
| `slope_term.cg_height` | m, shifts the load between front and rear wheels, 0 equal | wrong value shifts the parked hold between wheels |
| `slope_estimator.tau` | s, how slowly the accelerometer corrects the gyro | smaller follows a tilt faster, more fooled by acceleration |
| `observer.steer.b0`, `tau` | the loop's gain and lag (K / tau of the tuner's fit) | wrong b0 by 2x still works, a very wrong one acts late or hard |
| `observer.steer.wo` | rad/s, observer speed | higher reacts faster to a load, amplifies noise and delay |
| `observer.steer.hold_band`, `hold_cap` | parked inside the band the observer holds, at most this duty | keep the cap below the steering friction or a parked wheel creeps |
| `observer.steer.ki_scale` | the PID's ki times this while the observer runs | the observer removes the steady error instead |
| `slip.resid_abs`, `accel_thresh`, `speed_abs` | how far a wheel or the IMU may disagree with the wheels | lower flags slip sooner and falsely; higher misses a spin |
| `guard.*.i_cont`, `i_peak`, `tau_th` | A held for long, A for a short time, s heat time constant. The drive's `i_peak` 30 A caps the standstill duty at 0.5 (cold) and 0.18 (full heat); classic allows 1 | the allowed current falls from `i_peak` cold to `i_cont` at full heat; holding a scrubbing wheel on target draws about 4 A, so steering uses its heat budget in a few minutes |
| `guard.drive.rollaway`, `alpha_r`, `w_back` | a drive asked to move may not roll back faster than `w_back` rad/s | higher `alpha_r` pushes harder against a roll back |
| `guard.drive.b0`, `a` | the drive's speed model: rad/s^2 per duty (stall torque over the inertia of the wheel and a quarter of the rover) and 1 / tau | wrong by 2x still works; they set how much push roll-away asks for |
| `guard.drive.traction`, `lambda_max`, `dw_min` | the most push before a wheel slips, as a slip ratio and a speed margin; **off** | its ground speed is the slip detector's, from the IMU; crossing a bar it read the rover as sliding back and cut the drive push to 0 (section 7) |
| `guard.*.t_report`, `t_conflict`, `heat_hold` | s of no progress before "limited", s of conflict before "overload", heat at which a parked hold is flagged | longer waits mean fewer false alarms and later ones |
| `park.retrace`, `speed`, `max_distance`, `max_time` | a parked hold that overheats may back down the ground just driven | off leaves the alarm only |

## 4. Auto tuner (`nodes/autotune.yaml`, `autotune:=true`)

| Key | Controls |
|---|---|
| `apply`, `verify`, `verify_baseline` | apply gains at all (false: report only), check them on the rover, check the old gains on the same move |
| `loops`, `drive_common_mode` | which loops, and one model for the four drives (on the ground the chassis couples them) |
| `<loop>.excitation.amps`, `rates`, `hold` | size and speed of the identification moves; larger fits better and moves the rover more |
| `<loop>.gate.tc_ratios`, `tc_min` | closed loop time constant over the delay, stiffest first; larger is gentler |
| `<loop>.gate.ms_max`, `ms_max_perturbed` | peak sensitivity limits (1.5 means gain margin 3, phase margin 39 deg), nominal and with 1.3x gain and 1.5x delay |
| `<loop>.gate.r2_min`, `snr_min`, `cond_max` | how good a fit and an excitation must be before any gain is computed |
| `<loop>.gate.bounds`, `bound_hi_consistent` | a new gain must stay within these multiples of the present one |
| `<loop>.gate.overshoot_max`, `verify_*`, `hold_jitter_max` | what the checking move may do, on the model and on the rover |
| `max_duration`, `sat_abort_time`, `max_track_error` | aborts: run too long, duty at its limit, joint far from its setpoint |

A refused joint keeps its gains. The report says why, in `~/.ros/mobility_autotune/`.

## 5. Open questions before the real rover run

None of these is answered in the repository. Each can stop or distort a run.

| Question | Why it matters |
|---|---|
| Board values `to_be_confirmed` in `configs/boards/*.yaml`: motor and encoder names, `steer_zero`, current offsets and scales, limit switch `swap` and `normally_closed`, `drive_counts_per_motor_rev` | a wrong zero or sign steers the wheel the wrong way; the current scales feed the guard |
| Steering motor stall current and resistance (1.9 ohm is an estimate), efficiency of the worm and of the 2:1 drive stage, bus voltage (24 V assumed) | the guard's ratings, the duty window and the observer's `b0` follow from them |
| Guard ratings (`i_cont`, `i_peak`, `tau_th`) and the SmartElex 30D's own current limit and brake | placeholders; too low stops the rover, too high protects nothing |
| CAN feedback rate and delay (about 20 Hz and 0.1 s assumed) | the real drive gains (`kp` 0.05, `ki` 0.3) were set for the old motor, so retune on the rover |
| Steering angle resolution (8 or 12 bit) | sets the deadzone; 0.007 rad assumed [OPEN Q23] |
| IMU on the rover: mounting, frame, rate, `imu/data` present | the slope term and the slip detector need it |
| Rover mass (107.5 kg from the model) and the centre of gravity height | `k_slope` and the load shares |
| Steering current rating, which keeps `parts.steer_guard` off (section 6; `guard.steer.i_cont` 2.5 A is the motor's rated load current; its continuous limit is not published) | alone, `spot_cw` and `crab_diagonal` pass in Gazebo in dynamic mode, but over the 20 scenarios of the flat suite the steering heat budget runs out (holding a wheel on target draws about 4 A against 2.5 A) and the guard limits it, so a long mission could lose steering; set the rating from a measurement of the steering motor before dynamic mode runs on the rover |
| Traction rule in Gazebo: `crab_diagonal` once called a normal crab "sliding back" | seen in a single run, not understood; the ground speed of the traction rule needs filtering (proposed in the research code, not done) |
| Tuner on the rover: drive identification needs the wheels on the ground, steering identification needs them free to scrub | run `apply: false` first on the stand, then on the ground |
| Unity motor model (changed 2026-12-14 to rover_motors.yaml values, not yet run in the editor) | check Unity's speeds and the gains once in Play: no load 5.3 rad/s drive and 1.63 rad/s steering |

## 6. The steering guard is off: the issue and how to settle it

**What the guard does.** The safety filter (CBF) estimates each motor's current, turns it into a heat value, and narrows the
duty window of the loop as the heat rises, from `i_peak` when cold down to `i_cont` at full heat. On the drives it also
stops a roll back and reports a drive that cannot progress. `parts.steer_guard` puts the heat rule on the steering joints too.

**The issue.** Its input on steering is a guess. `guard.steer.i_cont` (2.5 A) is the rated load current of the motor, not a
published continuous limit, and the stall current and the winding resistance (1.9 ohm) are estimates. With no current
sensor in use the guard takes the current from the duty and those estimates. In Gazebo, holding a wheel on target against
scrub drew about 4 A by that estimate. Over the 20 scenarios of the flat suite the heat reached its limit and the guard
cut the steering, so `spot_cw` and `crab_diagonal` failed, although both pass when run alone from a cold start.

**What happens if this is ignored.**

| Choice | Result |
|---|---|
| Turn `steer_guard` on with these estimates | steering may weaken or stop during a long mission, in a crab, a spot turn or a hold on a slope; the rover is then steered by a guard that is guessing |
| Raise `i_cont` and `i_peak` until the failures go away | the filter protects nothing; a motor that really draws 4 A held for minutes overheats |
| Leave it off for ever | no thermal protection of the steering motors beyond what the driver does |

With `steer_guard: false` (now) the drives keep the filter, the steering joints run as in classic mode, and the rover is
unprotected against a steering stall until a person watches the steering motors.

**How to settle it.**

1. Measure the steering motor on the bench: winding resistance, stall current at 24 V, the steering driver's current limit,
   and whether the worm drive holds a load without current. Put them in `rover_motors.yaml` and `motors.md`.
2. Fill in the board current offsets and scales in `configs/boards/*.yaml` (`to_be_confirmed` now). The guard then heats
   its model with the measured current, and `guard.steer.use_measured` is already on.
3. On the rover, log the steering current while holding on target, turning in place, crabbing and climbing a slope. Read it
   on `mobility/diagnostics` (`current`, `current_source`, `heat`).
4. Set `guard.steer.i_cont`, `i_peak` and `tau_th` from those logs and the motor's data, with a margin.
5. Check: `guard_batch.py` with the new numbers (0 false alarms), then the flat suite in Gazebo with `steer_guard: true`
   (no scenario cut by the guard, `spot_cw` and `crab_diagonal` pass), then a long run on the rover with the guard on.
6. Only then set `parts.steer_guard: true` in `configs/mobility/nodes/dynamic.yaml`.

Until then the dynamic mode stays off on the rover (section 5).

## 7. Why the drive guard reported overloads in normal driving (found 2026-12-11)

In Gazebo, dynamic mode raised `overload` on the drives while the rover crabbed and crossed the bars, at heat 0.03 to 0.38,
so not from heat. The log of one drive showed the cause: asked for +2.7 rad/s with the wheel at 0.1, its duty window was
`[-0.47, 0.0]` (no forward push at all). The traction rule had cut the push to zero, because the ground speed it
compares the wheel with comes from the slip detector's IMU reference, and the impact of a bar made that reference read the
rover as sliding back. Roll-away then asked for push the window did not allow: a conflict for 0.3 s is the `overload`.
The wheels turned at half speed meanwhile.

Fixed by `guard.drive.traction: false`, and by correcting the drive speed model (`b0` 137 and `a` 26.2, the motor model
with the inertia of a quarter of the rover; 205 and 38.4 were wrong). In the bars world the alarms fell from 8 or more to 2
and the wheel speed failure went. **What is left:** the traction rule is switched off, so a spinning wheel is not limited
(the slip detector still reports it), and the drive's 30 A `i_peak` caps the standstill duty at 0.5, so a bar that needs
more push than that still raises `overload` (a real call, but the rating is an estimate). To switch traction on again, filter the
ground speed first (a Kalman filter on the IMU and wheel speeds was proposed in the research code, not built) and check
it on the bars and the crab.

## 8. A wheel that keeps moving after the command stops (effort stuck near 0.3)

**Found in a rover test (2026-12-11).** With no teleop command the wheel kept turning and the effort in
`mobility/diagnostics` stayed near 0.3 for a long time. It is not the ramp: the kinematics ramp brings the setpoint to 0
within 1.2 s.

**The mechanism (from the code).** At a zero setpoint the drive loop has no feedforward left, so its effort is the integral
plus a little proportional. The integral is not reset: it is clamped to `hold_i_limit` (0.3) and unwinds only by
`ki` x the MEASURED speed, `0.3 x speed` per second. With correct feedback the wheel stops in about 2 s and the effort
settles near 0. The loop can only stop the wheel if what it measures opposes the motion at the right size.

**What the model shows** (rover on the ground, 20 Hz and 0.1 s delay, W held 6 s then released):

| Speed feedback | While driving 0.6 m/s | After release |
|---|---|---|
| correct | effort 0.86 | stopped after about 2 s, effort 0 |
| reads 10 times too small | effort 1.0 (pinned), the wheel overspeeds | effort 0.27, falls to 0.04 over 18 s, the wheel still turns at 24 s |
| wrong sign | effort 1.0 | effort stuck at 0.40, the wheel turns at 1.9 rad/s for good |

An effort that goes to almost 1.0 whatever the teleop speed, and a wheel that does not stop, are the two signs of such a
feedback. Cutting the teleop speed does not help: the speed is not what drives the effort.

**To tell which, on the bench** (wheel off the ground): command about 0.3 m/s, which is 2 rad/s, one turn in 3.1 s. Read
`drive_velocity` on `mobility/wheel_feedback`. About 2.0: the feedback is right. About 0.2: the scale is wrong
(`drive_counts_per_motor_rev` in `configs/can/classes/wheel.yaml`, still `to_be_confirmed`). About -2.0: the sign is
wrong (`invert` for the drive encoder and motor in `configs/boards/<wheel>.yaml`, `to_be_confirmed`). The cause is the
feedback and is fixed there.

**The safety net now in `real_drive.yaml`:** `hold_i_limit: 0.0`. The integral is cleared at a zero setpoint, so a parked
wheel keeps no effort whatever the feedback. In the model a feedback that reads too small now stops at once; a wrong sign
leaves a creep of 0.23 rad/s (the adapter's deadband turns the smallest effort into duty 0.06) instead of 1.9 rad/s. It does
not replace the fix above. The cost: no integral hold on a slope; the driver brakes at zero duty.

## 9. Crab, full stick from one side to the other

**Seen on the rover:** after a full left crab, a full right stick did not go right; a diagonal left first made it work.

**Replayed through the solver before the fix** (`rover_drive_kinematics`, `max_wheel_turn_rate` 1 rad/s, `steer_limit` 90 deg):

| Stick, after a full left | What the front-left wheel does | The rover |
|---|---|---|
| full right, exactly lateral | stays at +90 deg and the drive reverses | goes right after about 2 s |
| full right with 2% forward on the stick | turns 180 deg the long way, to -88 deg, in about 6 s | moves forward and diagonally first, right only after about 6 s |
| full right with 2% backward | stays at +88 deg, the drive reverses | goes right after about 3 s |

**Cause:** `SteerFold.fold` may use a wheel angle or its reverse. For a command just past lateral the reverse falls a little
past the 90 deg limit and is counted as unreachable (a flat penalty of 10), so the wheel takes the 180 deg turn. A real stick
is never exactly lateral, so which way it goes depends on a few percent of the other axis.

**Fixed with `crab_lateral_snap`** (`configs/mobility/nodes/steering.yaml`, 0.1): in crab mode a command with less forward
than 0.1 of its sideways speed (about 6 deg from sideways) counts as exactly sideways, so the wheel never has to choose between
its two ways round. Replayed through the solver after a full left, a full right with 0 to 10% forward on the stick now reaches
the right-hand speed in 2.3 s with no forward bump, the wheel staying at +90 deg with the drive reversed. A command 15% forward
is outside the snap and still behaves as in the table above; raise the value to cover more. The snap drops the small forward
part of such a command on purpose.

To confirm on the rover, record `joy`, `cmd_vel_teleop`, `mobility/wheel_setpoints` and `mobility/wheel_feedback` while
crabbing full left, then full right: a steering setpoint that stays at +1.57 rad (and does not swing to about -1.5) shows it works.

## 10. From the stick to the wheel

The joystick drives the full range: a full stick is `max_speed` (0.6 m/s, `limits.yaml`), and the scale buttons are off
(`speed_scale` 1.0, `button_scale_up` and `button_scale_down` -1). The stick is shaped by a deadband of 0.08 and an
expo of 0.3, then times `max_speed`; the wheel speed is that over the wheel radius 0.14985 m; the effort is about
`kv` x that (`kv` 0.19), plus the loop's correction.

| Stick | Speed | Wheel | Effort from `kv` |
|---|---|---|---|
| 0.2 | 0.055 m/s | 0.37 rad/s | 0.07 |
| 0.5 | 0.21 m/s | 1.4 rad/s | 0.26 |
| 0.8 | 0.42 m/s | 2.8 rad/s | 0.53 |
| 1.0 | 0.60 m/s | 4.0 rad/s | 0.76 |

The first 18% of the stick asks for less than a free wheel starts at (about 0.3 rad/s through the adapter's 0.05 deadband).
Mid-stick changes the speed by about 0.06 m/s per 10% of the stick, near the top by 0.1 m/s. The drive's no-load speed is
0.79 m/s, so 0.6 m/s already uses 76% of the effort: under load the effort goes to almost 1.0, which is why the speed limit
leaves so little margin. The kinematics ramp (0.6 m/s in 1.2 s, 0.5 m/s^2) is slower than the teleop's own accel 1.0, decel 2.0
and stop 4.0 m/s^2, so it sets how fast the speed changes, up and down.
