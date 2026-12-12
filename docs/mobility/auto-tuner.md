# Auto tuner

The `autotune` node moves the wheels through `wheel_controller` and fits a model per loop. It computes PID gains with SIMC, checks
them on the model, applies them, verifies them on the rover and rolls back what got worse. `wheel_controller` keeps all its safety
logic, so the tuner can only choose setpoints and change gains. It ends after one run. The code is described in
[tuning/README](../../src/controls/mobility/rover_drive_control/rover_drive_control/tuning/README.md).

![The phases of a tuning run from the wait for feedback to the report, with the abort and the rollback](diagrams/auto-tuner.svg)

*One run. An abort at any phase restores the old gains.*

## Running it

```bash
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true autotune:=true
```

| Rule | Reason |
|---|---|
| `autotune:=true` starts `autotune` in place of `swerve_kinematics` and sets `gain_changes: true` on `wheel_controller` | the tuner is then the only publisher of `mobility/wheel_setpoints`; the steering mode service and `cmd_vel` are not served during the run |
| it needs `unity_control:=effort` and no `control_mode:=dynamic` | the launch refuses the others: the loops must run here, and the observers of the dynamic mode change what the tuner measures |
| it needs numpy and scipy | `exec_depend` of `rover_drive_control` |
| stop the stack after the report | the process exits with 0 after a run and 1 after an abort; the other nodes keep running |

Put the wheels off the ground for the steering run and on the ground for the drive run. The real rover's file sets `apply: false`
(identify and report only). Read section 0 of [drive_parameters](../hardware/drive_parameters.md) before any run on the rover.

## Phases

| Phase | Number in `AutotuneStatus` | What happens |
|---|---|---|
| wait | 0 | zero setpoints keep the controller fed until all eight joints have fresh feedback (under 0.3 s) and `mobility/state` is `RUNNING`, up to `wait_timeout` |
| precheck | 1 | held still for `precheck_time`: the noise of every joint, and later the feedback jitter |
| excite | 3 | the drive wheels first, with steering held at 0, then the steering joints. Drive legs alternate +a and -a so the rover ends about where it started |
| fit | 4 | per joint in a background thread while zero setpoints keep flowing; the drive can fit in common mode (below) |
| settle | 2 | half a second parked before a baseline or verification move |
| applying | 5 | new gains set on `wheel_controller` through its parameters, a verification move, a rollback of a loop kind that got worse |
| finished, aborted | 6, 7 | the report is written. The constants exist in the message, but the final line is published with phase 0 and `warning` true after an abort |

The fit uses a first order lag with a delay on duty to rate: a drive wheel as speed, a steering joint as an integrating angle.
In common mode the four drive wheels share one model of mean duty to mean speed and one gain set, because the chassis couples the
wheels on the ground.

The fit is an output error fit of the closed loop data, with every third block held out for cross validation. Candidates run from a stiff
closed loop to a gentle one (`tc_ratios`) and from a strong integral to a weak one (`ti_rules`); the first that passes every
check is taken, else the closest is reported with its reasons. A joint is refused for any of these:

- a poor held out fit, or an ill conditioned one
- too little excitation, or a delay at the search limit
- a peak sensitivity above `ms_max` on the model or `ms_max_perturbed` on the perturbed model
- an overshoot above the limit, or a gain outside its bounds
- a model that differs from the median of the four wheels by more than `consistency_tol`

Applied gains are checked by a move of `verify_amp` on the rover and compared with the same move made with the old gains
(`verify_baseline`): new gains that miss the absolute limits still pass when they are no worse. A failed verification rolls back
that loop kind and refuses its joints.

## Aborts

Any of these sends zero setpoints, rolls back what was applied and ends the run with code 1:

| Condition | Limit |
|---|---|
| `safety/estop` engaged | at once |
| the drive is not `running` | more than 0.5 s after a phase started |
| feedback goes stale | any joint older than 0.3 s |
| tracking error | above `max_track_error` of the loop kind for 0.5 s |
| saturation | a joint at `|u| >= 0.98` for `sat_abort_time` (0.5 s) |
| the whole run | longer than `max_duration` (90 s), counted from the end of the wait |
| no feedback or no running drive | after `wait_timeout` (30 s) |
| `wheel_controller` does not answer a gain change | after 5 s |

`wheel_controller` also refuses a gain that is negative or not a number, and applies an accepted one without a jump of the output.

## Topics

| | Topic | Type | QoS | Notes |
|---|---|---|---|---|
| out | `mobility/wheel_setpoints` | `sensor_msgs/JointState` | reliable, depth 10, every `1 / update_rate` (10 ms) | steering position (rad) and rate (rad/s), drive velocity (rad/s) |
| out | `mobility/autotune/status` | `rover_msgs/AutotuneStatus` | reliable, depth 10 | phase, joint, warning flag and the line the operator reads |
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | reliable, depth 50 | or `mobility/joint_states` with `feedback_msg: joint_states` |
| in | `mobility/effort_cmd` | `sensor_msgs/JointState` | reliable, depth 50 | the duty the fit needs |
| in | `mobility/state` | `rover_msgs/DriveState` | latched read | gate: `RUNNING` |
| in | `safety/estop` | `std_msgs/Bool` | live and latched | abort; no silence watchdog in this node |

It also reads and sets the gain parameters of `wheel_controller` through the parameter service of that node.

## Outputs

Files go to `output_dir` (default `~/.ros/mobility_autotune`), named `autotune_<domain>_<YYYYMMDD_HHMMSS>`:

| File | Holds |
|---|---|
| `.json` | summary, noise, events, feedback jitter, gains before and active, the model, gains, reasons and metrics per joint, the rough `k_slope` from the fit and the steering observer verdict |
| `.npz` | the raw samples of every joint |
| `.yaml` | a candidate file of the accepted joints, for `extra_params:=<file>` or copied by hand into `loops.yaml` or the target's file |

The `.yaml` also notes a rough `slope_term.k_slope` and, when the steering observer passes its gate, suggested `observer.steer`
values. The tuner never applies those. A refused joint keeps its gains. The `domain` in the name is the target (`gazebo`, `unity`, `mock`, `real`), set in each target's
file.

## Parameters

`configs/mobility/nodes/autotune.yaml`, node `autotune`. A target's file may override any key: `real_drive.yaml` sets
`apply: false`, drive `excitation.amps` [0.7, 1.4, 2.1] rad/s, `excitation.rate` 10 rad/s^2 and `gate.verify_amp` 1.0 rad/s.

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `update_rate` | 100.0 | Hz | setpoints and the fit's sample time |
| `feedback_msg` | `wheel_feedback` | | or `joint_states` |
| `apply` | true | | false: identify and report only |
| `verify` | true | | the verification move after applying |
| `verify_baseline` | true | | the same move with the present gains first |
| `loops` | `[drive, steer]` | | which loop kinds to tune |
| `max_duration` | 90.0 | s | cap of the whole run |
| `wait_timeout` | 30.0 | s | wait for fresh feedback and a running drive |
| `precheck_time` | 2.0 | s | held still |
| `sat_abort_time` | 0.5 | s | saturation that aborts |
| `consistency_tol` | 0.3 | share | a wheel's K, tau or delay this far from the median is refused |
| `drive_common_mode` | true | | one model for the four drive wheels |
| `observer_gate` | true | | report whether the steering observer passes its gate; never applied |
| `output_dir` | `""` | path | empty is `~/.ros/mobility_autotune` |
| `domain` | `unknown` | | name of the target in the report |

Per loop kind (`drive`, `steer`), group `excitation`:

| Key | Drive | Steer | Unit | Meaning |
|---|---|---|---|---|
| `amps` | [1.0, 2.0, 3.0] | [0.3, 0.5] | rad/s, rad | step sizes; 3 rad/s is 0.45 m/s; steering is large against the 0.025 rad encoder count |
| `rates` | [0.0] | [0.4, 0.8] | rad/s | steering ramp rate per amplitude, below the 1.63 rad/s of the axis |
| `hold` | 1.2 | 1.5 | s | per leg |
| `max_amp` | 4.0 | 0.6 | rad/s, rad | largest amplitude |
| `rate` | 0.0 | 0.0 | rad/s^2 | ramp of the steps, 0 is a step |
| `max_track_error` | 3.0 | 0.4 | rad/s, rad | abort when the joint lags this far for 0.5 s |

Group `gate` (the same keys for both kinds, values differ where shown):

| Key | Drive | Steer | Unit | Meaning |
|---|---|---|---|---|
| `ts` | 0.01 | 0.01 | s | sample time of the model, `1 / update_rate` |
| `max_delay` | 0.25 | 0.25 | s | upper end of the delay search |
| `tc_ratios` | 1.0 to 12.0, 14 values | same | x delay | closed loop time constant over the effective delay, stiffest first |
| `ti_rules` | [simc, slow, slower] | same | | integral strength, strongest first |
| `ladder` | `ti_first` | `tc_first` | | order of the candidates; steering takes the stiffest P first |
| `tc_min` | 0.03 | 0.03 | s | floor of the closed loop time constant |
| `r2_min` | 0.8 | 0.8 | | held out fit quality |
| `bound_hi_consistent`, `r2_consistent` | 10.0, 0.95 | same | x gain, R2 | a joint refused only by an upper gain bound passes when its model agrees with the others and fits this well |
| `cond_max` | 1000.0 | 1000.0 | | largest condition number of the fit |
| `snr_min` | 4.0 | 4.0 | | spread of the record over the noise at rest |
| `ms_max`, `ms_max_perturbed` | 1.5, 2.0 | same | | peak sensitivity; 1.5 gives a gain margin of 3 or more and a phase margin of about 39 deg |
| `k_perturb`, `theta_perturb` | 1.3, 1.5 | same | x | plant gain and delay of the perturbed model |
| `jitter` | 0.0 | 0.0 | s | replaced by the measured feedback jitter (p95) |
| `nonlinear_gain_margin` | 0.0 | 0.0 | x | above 1 rejects a sustained oscillation at the gains times this |
| `overshoot_max` | 0.10 | 0.15 | share of the move | |
| `overshoot_abs_max` | 0.0 | 0.06 | rad | above 0 judges overshoot in units |
| `bounds` | kp, ki 0.02 to 4.0; kd 0 to 4.0; kv, kr 0.25 to 4.0; ks 0 to 4.0 | same | x present gain | a candidate gain must stay inside |
| `ks_abs_max` | 0.3 | 0.3 | duty | largest `ks` and `kf` |
| `friction_eps` | 0.05 | 0.05 | rad/s | smoothing of the friction sign |
| `verify_amp` | 1.5 | 0.3 | rad/s, rad | verification move |
| `verify_hold` | 2.0 | 3.0 | s | steering holds long enough to see hunting parked |
| `verify_rate` | 5.0 | 0.6 | rad/s^2, rad/s | setpoint ramp of the move |
| `verify_band_abs` | 0.1 | 0.05 | rad/s, rad | settling band |
| `hold_jitter_max` | 0.0 | 0.0087 | rad | parked back and forth limit, 0 is off |
| `hold_check_time` | 5.0 | 5.0 | s | parked time in that check |
| `use_derivative` | true | true | | D for an integrating loop whose lag clearly exceeds its delay |
| `two_dof` | true | true | | 2-DOF reference from the identified delay and lag |
| `friction_ff` | false | false | | friction push `kf` from the identified friction |
| `predictor` | false | false | | Smith predictor for a loop behind a slow link |
| `kf_frac`, `kf_band` | 0.7, 0.005 | same | share, rad/s or rad | size and dead band of the friction push |

Group `steer.observer_gate` (steering only, report): `wo_ladder` [20, 15, 10] rad/s, `ki_scale` 0.25, `out_limit` 0.5 duty,
`rate_limit` 2.0 duty/s, `b0_errs` [0.5, 2.0], `tau_min` 0.001 s, `iae_slack` 1.3, `load` 0.15 duty, `load_gain` 0.8,
`hold_band_x` 1.0, `hold_cap_frac` 0.5.

## Failure behaviour

| Event | Result |
|---|---|
| Missing or malformed key | the node stops at start and names the key and `configs/mobility/nodes/autotune.yaml` |
| No joint passes | gains unchanged, the report states it |
| `wheel_controller` refuses the gains | the run aborts; a refused rollback ends it with `ROLLBACK FAILED` |
| Process ends | zero setpoints are sent on exit |
