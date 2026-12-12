# Park retreat and the safety guard

The guard keeps each motor within its heat budget and keeps a drive that is asked to move from rolling back. The park
supervisor watches the guard. When a parked hold on a slope overheats, it raises an alarm and may back the rover down the path it
just drove. Both belong to the [dynamic mode](dynamic-mode.md) and run only in the running state.

**Nothing checks what is behind the rover.** A retreat drives backwards on its own for up to 2 m. `park.retrace: false` in
`configs/mobility/nodes/dynamic.yaml` leaves the alarm only. A retreat has not been tried on the rover.

![The guard flags a hot parked hold; the supervisor retreats or only alarms, then holds until a drive command arrives; an e-stop or a brake drops the alarm](diagrams/park-retreat.svg)

*The park supervisor. The e-stop reset on the left ends any alarm and any retreat.*

## The guard

The guard is a filter of the duty of each guarded joint: all drive joints, and the steering joints only with
`parts.steer_guard`. Each rule is a barrier that may shrink no faster than a set rate. Because the duty enters every rule in a
linear way, the filter is a clamp.

| Rule | Limits | Where it acts | File |
|---|---|---|---|
| Heat | the motor current. A thermal model (`tau_th`) tracks the heat; the allowed current is `i_peak` cold and falls to `i_cont` at full heat | duty window the PID clamps to, so its anti windup sees it | `safety/motor_heat.py` |
| Roll-away | a drive asked to move may not run backwards faster than `w_back`. It asks for a minimum push in the commanded direction | after each drive PID; the heat window gives way and a conflict is reported | `safety/rules/rollaway_rule.py` |
| Traction | the push a wheel may give before it slips (off by default) | narrows the duty window | `safety/rules/traction_rule.py` |
| Progress report | a drive asked to move that the guard holds back and that does not progress | sets a joint state below | `safety/rules/progress_report.py` |

The current that heats the model is the board's sensor reading while it is fresh (`meas_timeout`), else the model's
`(u x v_bus - ke x gear x speed) / resistance`. The ratio of measured to modelled current corrects the model. Readings that
disagree by more than `max(xcheck_abs, xcheck_rel x model)` for `xcheck_time` set `sensor_mismatch`. The motor data come from
`rover_description/config/rover_motors.yaml`.

| Joint state | Meaning | Duty window |
|---|---|---|
| `ok` | nothing wrong | wide, from the heat barrier |
| `limited` | a limit binds and there is no progress for `t_report` (2.0 s): the rover is held | as binding |
| `overload` | roll-away needs more than the heat budget or full duty for `t_conflict` (0.3 s): it cannot hold or climb here | as binding |
| `hold_hot` | parked, holding above `i_cont`, heat at or above `heat_hold` (0.9) for `t_hold` (1.0 s) | wide: a parked drive is never limited, releasing a hold on a slope rolls the rover |

The state clears when the command stops, or for `hold_hot` when the hold is back under `i_cont` or the joint moves again.

## The park supervisor

| Event | Supervisor reaction |
|---|---|
| A drive reports `limited` or `overload` | alarm for the planner. The setpoints are left alone. The alarm clears after `park.quiet_time` (0.5 s) of drive commands about zero |
| A parked drive reports `hold_hot` | parked alarm. If a retreat is allowed it starts, else the alarm states why not and the operator moves the rover |
| A retreat ends | the rover holds still (`hold`) |
| A drive command arrives during a parked alarm, retreat or hold | the supervisor clears its alarm and hands control back |
| E-stop, a braking state or a return to `running` | `DynamicLoops.reset()` resets the supervisor: no alarm, no retreat. After a release nothing moves until a new parked alarm |

A retreat is allowed only when all of these hold:

- `park.retrace` is true.
- The rover has just driven a path. The supervisor tracks the net wheel travel along the present drive command and forgets it
  when the command is about zero. A retreat uses up that path, so a second alarm cannot retrace the same ground.
- The hold pushes the way the rover came up, so backing down is downhill.

During the retreat the steering holds the angles of the path and each drive runs at `park.speed` against the driven
direction. It ends, and the rover holds, at the first of these:

| End condition | Limit |
|---|---|
| gentler ground: the largest drive current stays under `park.on_ground` x `i_cont` while moving at half the retreat speed | for `park.t_ground` (1.0 s) |
| distance | the smaller of `park.max_distance` (2.0 m, as wheel radians) and the path just driven |
| time | `park.max_time` (20 s) |
| a wheel stalls while backing down | a drive guard in `overload` |

The alarm stays until a drive command arrives, so a rover that holds after a retreat does not move again by itself.

## Outputs

`mobility/guard` (`rover_msgs/DriveGuard`) is published at `diagnostics_rate` (5 Hz) whenever `parts.guard` is on:

| Field | Meaning |
|---|---|
| `alarm` | `NONE` 0, `ALARM` 1 (the operator or planner acts), `RETRACE` 2 (backing down), `HOLD` 3 (retreat ended, holding) |
| `reason` | why the alarm is up, empty without one |
| `cannot_progress` | joints in `limited` or `overload`: the planner's cue |
| `hot_holds` | parked drives holding above their rating with the heat budget nearly spent |

The events are logged once each. An overload alarm or a hot parked hold is an error, a clear or the end of a retreat is info, and a
guard joint changing to `limited`, `overload` or `hold_hot` is a warning.

## Parameters

`configs/mobility/nodes/dynamic.yaml`, node `wheel_controller`. The values marked estimate are to be measured; the ratings come
from the motor data in [drive_parameters](../hardware/drive_parameters.md) and [motors](../hardware/motors.md).

### park

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `retrace` | true | | a parked hold that overheats may retrace the path just driven |
| `speed` | 0.1 | m/s | speed while retracing |
| `on_ground` | 0.8 | x `i_cont` | a load under this is gentler ground |
| `t_ground` | 1.0 | s | time under that load that ends the retreat |
| `max_distance` | 2.0 | m | farthest retreat |
| `max_time` | 20.0 | s | longest retreat |
| `quiet_time` | 0.5 | s | stopped commands that clear an overload alarm |

### guard.drive and guard.steer

Where the two columns are equal, one value is shown.

| Key | Drive | Steer | Unit | Meaning |
|---|---|---|---|---|
| `i_cont` | 11.0 | 2.5 | A | continuous rating from the data sheet (drive: 25 % duty, continuous is less, estimate) |
| `i_peak` | 30.0 | 7.5 | A | short time rating (estimates; steering stall is about 12.6 A) |
| `tau_th` | 60.0 | 60.0 | s | thermal time constant (estimate) |
| `rollaway` | true | false | | the roll-away rule |
| `b0` | 137.0 | 102.0 | rad/s^2 per duty | drive: 124 N m stall torque over 0.9 kg m^2; steering unused |
| `a` | 26.2 | 62.5 | 1/s | back-EMF and viscous damping over the same inertia; steering unused |
| `alpha_r` | 3.0 | 3.0 | 1/s | how fast the roll-away barrier may shrink |
| `w_back` | 0.4 | 0.4 | rad/s | backwards speed allowed against the command (6 cm/s on 0.15 m wheels) |
| `wo` | 15.0 | 15.0 | rad/s | bandwidth of the speed and load observer |
| `move_min` | 0.2 | 0.2 | rad/s | a drive setpoint that counts as asked to move |
| `err_min` | 0.05 | 0.05 | rad | a steering error that counts as asked to move |
| `bind_tol` | 0.02 | 0.02 | duty | this close to a window edge counts as binding |
| `progress_frac` | 0.25 | 0.25 | share | progress under this share of the command counts as none |
| `t_progress` | 3.0 | 3.0 | s | averaging time of the progress |
| `t_report` | 2.0 | 2.0 | s | binding without progress before `limited` |
| `t_conflict` | 0.3 | 0.3 | s | conflict before `overload` |
| `use_measured` | true | true | | heat from the boards' current sensors while fresh |
| `meas_tau` | 0.2 | 0.2 | s | low pass on the measured current |
| `meas_timeout` | 0.3 | 0.3 | s | an older reading falls back to the model |
| `k_tau` | 5.0 | 5.0 | s | filter of the measured over modelled ratio |
| `k_min_current` | 1.0 | 0.3 | A | below this model current the ratio is not learned |
| `xcheck_abs` | 2.0 | 1.0 | A | allowed difference of measured and modelled current |
| `xcheck_rel` | 0.5 | 0.5 | share | or this share of the model |
| `xcheck_time` | 3.0 | 3.0 | s | disagreement time before `sensor_mismatch` |
| `traction` | false | false | | the traction rule |
| `lambda_max` | 0.3 | 0.3 | share | slip ratio allowed at speed |
| `dw_min` | 1.5 | 1.5 | rad/s | slip speed allowed near standstill |
| `alpha_t` | 15.0 | 15.0 | 1/s | how fast the traction barrier may shrink |
| `ground_timeout` | 0.3 | 0.3 | s | an older ground speed turns the traction rule off |
| `t_slip_report` | 1.0 | 1.0 | s | sliding back before the guard reports a slipping hold |
| `w_stall` | 0.3 | 0.3 | rad/s | a parked drive slower than this is not turning |
| `heat_hold` | 0.9 | 0.9 | heat | heat at which a parked hold above `i_cont` is flagged |
| `t_hold` | 1.0 | 1.0 | s | time of that before `hold_hot` |

## Failure behaviour

| Event | Result |
|---|---|
| E-stop, brake, stale setpoints | the supervisor is reset, the plain loops hold the wheels; the heat of the guard is kept |
| Current sensor missing or older than 0.3 s | the heat model uses the modelled current |
| Current and model disagree | `sensor_mismatch` is true on that joint and the wheel row of `mobility/health` warns |
| Retreat refused | the alarm text says why: retracing off, no path just driven, or retracing would go uphill |
