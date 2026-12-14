# Dynamic mode

`control_mode: dynamic` runs the eight loops of `wheel_controller` with add-ons that react to the ground and the load. These are a
slope term from the IMU, disturbance observers, a slip detector and a safety guard with a park supervisor. The wheel setpoints, the
effort topic and the drive state stay as in `classic` mode. The guard and the park retreat have their own page,
[park-retreat-and-guard](park-retreat-and-guard.md); the code of the folder is described in
[dynamic/README](../../src/controls/mobility/rover_drive_control/rover_drive_control/dynamic/README.md).

![One tick: the park supervisor, the slope term, the observers, the safety guard and the eight PIDs, with the IMU and the current sensors as inputs](diagrams/dynamic-loop.svg)

*One tick of the loops in the running state. The IMU feeds the terrain part, the current sensors feed the guard.*

## Switching it on

| Where | How |
|---|---|
| `configs/mobility/nodes/loops.yaml` | `control_mode: classic` (default) or `dynamic`, read at start |
| `mobility.launch.py` | `control_mode:=dynamic` sets it for one start; `file` (default) keeps the file value |
| Add-ons | `configs/mobility/nodes/dynamic.yaml`, group `parts`: each add-on is on or off |

`dynamic` is refused at start in these cases:

- `remote: true`, because the loops run in this node only
- a value of `dynamic.yaml` that is negative or not a number
- a guard with `i_cont` not above 0 or `i_peak` below `i_cont`
- `guard.drive.b0` or the `b0` of an enabled observer not above 0

The launch refuses `control_mode:=dynamic` with `unity_control:=setpoint` or `twist`, and
`autotune:=true` together with `control_mode:=dynamic`, because the observers change the loops the tuner measures. The
start log line names the mode and the add-ons that are on.

`dynamic.yaml` is read in both modes, so a missing key stops the node in either one. Only `dynamic` checks the ranges.

## Parts

| Part (`parts.<name>`) | Default | Job | Where |
|---|---|---|---|
| `slope_term` | on | duty that holds the weight of the rover on a slope, added to each drive loop | `dynamic/load/slope_term.py`, `slope_estimator.py` |
| `steer_observer` | on | disturbance observer on each steering loop, adds a duty against load the model does not explain | `dynamic/load/disturbance_observer.py` |
| `drive_observer` | off | one observer on the mean speed of the four drive wheels | same |
| `slip` | on | slip of each wheel and of the whole rover, from the wheels and the IMU | `dynamic/slip/` |
| `guard` | on | heat, roll-away and traction limits on the drive duty, and the park supervisor | `dynamic/safety/` |
| `steer_guard` | off | the same filter on the steering joints, off until their current rating is measured | `dynamic/node/dynamic_mode.py` |

The traction rule inside the guard (`guard.drive.traction`) is off. Its ground speed comes from the IMU and read a rover that
crosses a bar as sliding back, which cut the drive push.

## Inputs and outputs

| | Topic | Type | QoS and rate | Notes |
|---|---|---|---|---|
| in | `imu/data` | `sensor_msgs/Imu` | reliable, depth 50 | gyro and specific force, turned into `base_link` axes by the fixed transform from the IMU frame, looked up at the first sample. Needed by `slope_term` and `slip` |
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | reliable, depth 10 | a second subscription for `steer_current` and `drive_current` (A), only with `guard`; NaN means no sensor |
| out | `mobility/guard` | `rover_msgs/DriveGuard` | reliable, depth 10, at `diagnostics_rate` (5 Hz) | alarm, reason, joints that cannot progress, parked drives holding hot |
| out | `mobility/slip` | `rover_msgs/DriveSlip` | reliable, depth 10, at `diagnostics_rate` | slip of the rover and of each wheel; sent while the slip detector has run |
| out | `mobility/slope` | `rover_msgs/SlopeEstimate` | reliable, depth 10, at `diagnostics_rate` | pitch, roll, `k_slope`, `cg_height` and the largest slope duty; sent while the slope term runs |
| out | `mobility/diagnostics` | `diagnostic_msgs/DiagnosticArray` | at `diagnostics_rate` | each joint's status gains `guard_state`, `current`, `current_source`, `heat`, `duty_low`, `duty_high`, `traction_limited`, `sensor_mismatch`, and goes to WARN with `guard: <state>` while the guard is not `ok` |

`mobility_health` reads those joint values and adds them to each wheel row: see [health](health.md#dynamic-mode).

## Order of one tick

Only the `running` state uses the add-ons. A braking state holds the wheels with the plain loops.

1. The park supervisor may replace the setpoints (a retreat or a hold).
2. The slope term gives each drive loop a duty from the gravity direction and the wheel's steering angle.
3. The observers get the last duty applied, without the slope duty, and add their own duty. The `ki` of a loop kind with an
   observer is multiplied by `observer.<kind>.ki_scale` (0.25), because the observer removes steady errors.
4. The guard gives each guarded joint a duty window from its motor heat and the speed it is asked for.
5. The loops run inside that window. The roll-away rule acts on each drive loop's output after its PID.

## The terrain part

| Piece | Job |
|---|---|
| Slope estimator | gravity direction in the rover frame: a complementary filter of the gyro and the accelerometer |
| Slope term | per wheel, `k_slope` x load share x the sine of the slope along the wheel's rolling direction, clamped to `max_duty` and rate limited |
| Slope calibrator | learns `k_slope` while parked and still on a slope above `min_slope_deg` |
| Slip detector | three checks: each wheel against one rigid body fit, the body acceleration the wheels imply against the IMU, and an IMU reference speed |

The estimator takes the rover's own acceleration from the wheel speeds. Its trust is 0 (gyro only) while a wheel slips, when the
measured gravity is off by more than `max_mismatch`, or when the own acceleration is above `max_accel`. Parked and steady it trusts the
accelerometer even when the slip detector objects, so a bad start heals. The calibrator's new `k_slope` applies once the rover moves
again, because changing the term while parked makes the integrators settle again. The slip detector also reports a slip ratio and
a ground speed per wheel, and a `stuck` flag.

Without a fresh IMU sample the slope term ramps to 0: an IMU older than `slope_term.imu_timeout` (0.2 s) gives no slope duty.
The estimate starts only below `slope_estimator.start_speed` (0.05 m/s).

## After a stop

`wheel_controller` resets the dynamic mode when it re-enters `running` and when it enters `braking` or `braking_stale`. The
loops and the observers start fresh, the slope term ramps from 0 and the park supervisor drops its alarm and any retreat. The
guard keeps its heat: a motor does not cool because the software restarted.

## Parameters

All keys are in `configs/mobility/nodes/dynamic.yaml`, node `wheel_controller`, loaded after `loops.yaml` on every target.
Values marked estimate are to be measured on the rover. The guard and park keys are in
[park-retreat-and-guard](park-retreat-and-guard.md#parameters).

### slope_estimator

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `tau` | 1.0 | s | how slowly the accelerometer corrects the gyro |
| `filter_tau` | 0.1 | s | low pass on the accelerometer and the body speed |
| `still_speed` | 0.03 | m/s | body speed that counts as standing |
| `still_trust` | 0.5 | | trust while standing steady and the slip detector objects |
| `still_mag_tol` | 0.03 | share of G | standing counts only with the force magnitude within this share of G |
| `still_tau` | 1.0 | s | low pass of the specific force for the standing check |
| `still_time` | 1.0 | s | standing this long before `still_trust` applies |
| `still_jump` | 0.5 | m/s^2 | the fast force must stay within this of the slow one |
| `max_mismatch` | 0.15 | share of G | no correction while the measured gravity is further than this from G |
| `max_accel` | 3.0 | m/s^2 | no correction above this own acceleration |
| `start_speed` | 0.05 | m/s | the estimate starts only below this speed |

### slope_term

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `k_slope` | 0.319 | duty per unit sin(slope) | the weight of a quarter rover (107.5 kg, 0.15 m wheels) over the 123.9 N m one unit of duty gives at standstill; the parked calibration refines it |
| `cg_height` | 0.0 | m | centre of gravity height for the load shares; 0 gives equal shares (not measured) |
| `max_duty` | 0.4 | duty | largest slope duty of one wheel |
| `deadband` | 0.02 | sin | a slope sine below this gives 0 |
| `rate_limit` | 1.0 | duty/s | slew of the slope duty |
| `min_share` | 0.25 | | smallest load share of a wheel |
| `imu_timeout` | 0.2 | s | an older IMU sample ramps the term to 0 |

### slope_calibrator

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `enabled` | true | | learn `k_slope` while parked |
| `min_slope_deg` | 8.0 | deg | smaller slopes are carried by static friction |
| `still_speed` | 0.01 | m/s | speed that counts as still |
| `settle_time` | 1.5 | s | still time before sampling |
| `sample_time` | 2.0 | s | sampling time |
| `max_steer_dev` | 0.15 | rad | wheels must be straight or reversed within this |
| `alpha` | 0.5 | | share of the measured value taken per accepted park |
| `k_low`, `k_high` | 0.5, 2.0 | x present value | bounds of the learned value |

### observer.steer and observer.drive

The steering observer is of order 2 on the steering angle, the drive observer of order 1 on the mean drive wheel speed.

| Key | Steer | Drive | Unit | Meaning |
|---|---|---|---|---|
| `b0` | 102.0 | 137.0 | rad/s^2 per duty | acceleration of one unit of duty (steer: 1.63 rad/s per duty over `tau`, estimate) |
| `tau` | 0.016 | 0.038 | s | lag of the joint (steer estimate); the auto tuner's fit replaces `b0` and `tau` |
| `wo` | 15.0 | 8.0 | rad/s | observer bandwidth, well below 1 / loop delay |
| `out_limit` | 0.3 | 0.3 | duty | largest observer duty |
| `rate_limit` | 2.0 | 2.0 | duty/s | slew of the observer duty |
| `hold_band` | 0.007 | 0.0 | rad | parked on target inside this error: the observer holds |
| `hold_cap` | 0.02 | inf | duty | duty kept while held, below the steering friction |
| `ki_scale` | 0.25 | 0.25 | | `ki` of the loop kind times this while the observer runs |

### slip

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `resid_abs`, `resid_rel` | 0.12, 0.25 | m/s, share | a wheel this far from the rigid fit slips |
| `accel_thresh` | 1.2 | m/s^2 | acceleration mismatch of the whole rover |
| `speed_abs`, `speed_rel` | 0.12, 0.25 | m/s, share | speed mismatch against the reference |
| `filter_tau` | 0.1 | s | low pass on the wheel speeds, as on the IMU |
| `ref_tau` | 0.3 | s | pull of the reference speed towards the wheels |
| `on_time`, `off_time` | 0.1, 0.4 | s | a flag rises after `on_time` and drops after `off_time` |
| `max_latch` | 3.0 | s | the IMU reference is trusted this long, then restarts from the wheels |
| `stuck_cmd` | 0.08 | m/s | command that counts as driven |
| `stuck_progress` | 0.2 | share | progress under this share of the command is none |
| `stuck_time` | 0.8 | s | time without progress before `stuck` |

## Failure behaviour

| Event | Result |
|---|---|
| IMU silent or older than 0.2 s | slope duty ramps to 0; the slip detector and estimator wait for a sample |
| IMU frame not in the transform tree yet | IMU samples are ignored until `base_link` to that frame is known |
| No current reading, or one older than `guard.*.meas_timeout` | the guard heats its model from the modelled current |
| E-stop, brake or stale setpoints | add-ons reset, plain loops hold the wheels; see [safety-and-estop](safety-and-estop.md) |
| `remote: true` with `dynamic` | refused at start |

The real rover stays on `classic`: its file does not set `control_mode`, and the values marked estimate wait for bench checks.
