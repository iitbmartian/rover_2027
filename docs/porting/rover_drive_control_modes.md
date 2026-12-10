# Port plan: drive control modes

Status: approved by Apratim Anand on 2026-12-10

## Summary

Today the drive stack has one way to run its eight loops: a plain PID per joint. This port adds a second way,
`dynamic`, and the PID auto tuner, both from the team's drive research code. `classic` stays the default
and stays exactly what runs today. A launch argument or one YAML key picks the mode.

`dynamic` keeps the PID and its gains. It adds terms that cancel the load a terrain puts on a wheel. It also adds
guards that stop the motors overheating or the rover rolling back:

| Part | Does | Loops |
|---|---|---|
| slope term | adds the duty that holds the rover's weight on a slope, from the IMU and the wheel speeds | drive |
| slope calibration | measures the slope gain while parked, applies it on the next move | drive |
| disturbance observer (ESO) | estimates the load the PID has not seen yet and adds the duty against it | steering |
| slip detector | flags a wheel that spins or slides and holds the slope term while it does | drive |
| current and heat guard (CBF filter) | keeps each motor's estimated current and heat in bounds and never cuts braking; reports "cannot progress" | drive, steering |
| parked hot supervisor | a rover parked on a slope that overheats raises an alarm and may back down the ground it just drove | drive |

The auto tuner is a node that runs on request. It moves the wheels, fits a model, computes gains, checks them
against perturbed models, applies them, and verifies them. It rolls back if they are worse.

Size: about 4,500 lines of logic and 160 tests in the source. All of it moves to the repository's rules: frozen
dataclasses, every value from YAML, thin nodes, messages in `rover_msgs`. The calibration of the motors comes
before this port, as its own change.

## Before and after

| Before | After |
|---|---|
| `wheel_controller`: eight `Pid` | `wheel_controller`: eight `Pid`, and with `control_mode: dynamic` the add-ons of `loops/` and `dynamic/` |
| no tuner | `autotune` node, started with `autotune:=true` |
| gains read once at start, changes refused | the same, unless `gain_changes: true` (the tuner needs it) |
| `mobility/diagnostics` only | also `mobility/guard`, `mobility/slip`, `mobility/slope`, `mobility/autotune/status` (new messages) |

New files, all inside existing packages and folders. No file moves or is renamed.

```
src/controls/mobility/rover_drive_control/rover_drive_control/
  pid/            pid.py (+ added inputs, bit identical when unused), pid_gains.py (+ fields)
  dynamic/        new feature folder
    load/         slope_estimator.py  slope_calibrator.py  disturbance_observer.py
    safety/       motor_heat.py  cbf_filter.py  stall_guard.py  park_supervisor.py
    slip/         slip_detector.py
    dynamic_settings.py   one frozen dataclass per part, built from YAML
    dynamic_loops.py      runs the parts around WheelController each tick
  tuning/         new feature folder: autotune_node.py, excitation.py, system_id.py,
                  tuning_rules.py, gain_gate.py, tuning_run.py
  loops/          wheel_controller_node.py (+ mode, + gain changes), wheel_controller.py (+ hooks)
src/interfaces/rover_msgs/msg/   DriveGuard.msg  DriveSlip.msg  WheelSlip.msg  SlopeEstimate.msg
                                 AutotuneStatus.msg   (new)
configs/mobility/nodes/          loops.yaml (+ control_mode, gain_changes)  dynamic.yaml (new)
                                 autotune.yaml (new)
src/bringup/rover_bringup/launch/mobility.launch.py   (+ control_mode:=, autotune:=)
src/simulation/rover_unity/project/.../MobilityPid.cs (+ the same PID inputs, parity kept)
src/tests/...                    the suites below
```

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | `control_mode` in `loops.yaml`, `classic` or `dynamic`; launch argument `control_mode:=` of the same name, its default read from that file | one switch, YAML first | low | launch test, parameter test |
| S2 | `dynamic.yaml` holds every add-on's values, each part with its own `enabled`; read only in `dynamic` mode | one file to tune, `classic` reads nothing new | low | `unknown_parameters`, missing value stops the node |
| S3 | Five new messages in `rover_msgs` (DriveGuard, DriveSlip, WheelSlip, SlopeEstimate, AutotuneStatus) in place of the source's JSON strings, listed below the table | messages live in `rover_msgs` | shared area: append only, `message_check` | message test, contracts |
| S4 | `dynamic/` and `tuning/` feature folders in `rover_drive_control` | same group, one user each, no new package | low | `shape_check`, `dep_lint` |
| S5 | `autotune` node, its file `configs/mobility/nodes/autotune.yaml`, launch argument `autotune:=false` | starts only on request | medium: moves the wheels | node test, mock run |
| S6 | `PidGains` gets `ref_delay`, `ref_tau` (2-DOF), `kf`, `kf_band` (friction), `sp_k`, `sp_tau`, `sp_delay` (Smith predictor), all 0 by default; `Pid.update` gets `u_add` and `u_lim` | the hooks the add-ons and the tuner use | medium: the core loop | characterization: bit identical outputs with defaults |
| S7 | `MobilityPid.cs` gets the same | Unity holds a line-for-line copy | medium | Unity parity tool |
| S8 | Contract entries, `contract_problems`, parameter-file tests and a launch test, per the repository rules | rules | low | `rover check` |

The messages of S3:

| Message | Holds |
|---|---|
| `DriveGuard` | the guard's alarm: kind, reason, the joints that cannot progress or hold hot |
| `DriveSlip`, `WheelSlip` | the whole rover and each wheel: slipping, stuck, slip ratio, ground speed |
| `SlopeEstimate` | pitch and roll from the slope estimator, the slope gain in use |
| `AutotuneStatus` | stage, joint, result and reason of a tuning run |

`WheelSlip` holds one wheel, so `DriveSlip` carries the four of them with a header. `WheelGuard` is
dropped (review 2026-12-10, Apratim Anand): the guard's state per joint goes as values on each joint's
status in `mobility/diagnostics`, which `mobility_health` copies into its wheel rows on `mobility/health`.
`DriveGuard` keeps only the alarm, which the planner needs whether or not the health node runs.
Approved 2026-12-10, from what the source publishes as JSON:

```text
# DriveGuard.msg: the dynamic mode's safety alarm, for the operator and the planner. wheel_controller
# publishes it on mobility/guard while control_mode is dynamic. The guard's state per joint
# (current, heat, duty window) is in mobility/diagnostics and mobility/health.
uint8 NONE=0              # no alarm
uint8 ALARM=1             # alarm only, the operator or planner acts
uint8 RETRACE=2           # parked hold overheating: retracing the path just driven
uint8 HOLD=3              # retrace ended, holding until a drive command arrives
std_msgs/Header header
uint8 alarm
string reason             # why the alarm is up, empty without one
string[] cannot_progress  # joints the guard reports as limited or overloaded: the planner's cue
string[] hot_holds        # parked drives holding above their rating with the heat budget nearly spent
```

```text
# DriveSlip.msg: wheel slip from the slip detector, on mobility/slip.
std_msgs/Header header
bool any                  # a wheel or the whole rover slips
bool vehicle              # the whole rover slides: the IMU disagrees with the wheels
bool stuck                # the wheels turn and the rover does not move
float32 reference_vx      # m/s, body speed reference, forward positive
float32 reference_vy      # m/s, left positive
WheelSlip[] wheels        # all 4
```

```text
# WheelSlip.msg: one wheel, an element of DriveSlip.
string wheel              # fl, fr, bl or br
bool slipping
float32 slip_ratio        # (wheel speed - ground speed) / ground speed, along the roll direction
float32 residual          # m/s, wheel speed minus the rigid-body fit of all 4
float32 ground_speed      # m/s, the ground under the wheel along its roll direction
```

```text
# SlopeEstimate.msg: gravity from the slope estimator and the slope term in use, on
# mobility/slope.
std_msgs/Header header
bool ready                # false: no estimate yet, the slope term is 0
float32 trust             # 0 to 1
float32 pitch             # rad, nose down positive (REP 103)
float32 roll              # rad, left side up positive (REP 103)
float32 k_slope           # duty per unit sin(slope), in use
float32 cg_height         # m, in use
uint32 learned            # parked calibrations applied since start
float32 max_duty          # largest slope duty added this step, -1 to 1
```

```text
# AutotuneStatus.msg: progress of a tuning run, from autotune on mobility/autotune/status.
uint8 WAIT=0              # waiting for the drive to run and the e-stop to be released
uint8 PRECHECK=1          # noise at rest, feedback jitter
uint8 SETTLE=2
uint8 EXCITE=3            # moving the wheels to identify each joint
uint8 FIT=4               # model fit and gain rules
uint8 APPLYING=5          # new gains set, verified, rolled back on a miss
uint8 FINISHED=6
uint8 ABORTED=7
std_msgs/Header header
uint8 phase
string joint              # the joint this line is about, empty for the whole run
bool warning              # a rejection, rollback or abort
string text               # the line, as the operator should read it
```

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | Source defaults written in code move to YAML. A missing value stops the node | one rule | low | parameter tests |
| C2 | Module functions and dict state become classes with frozen settings | object rules | low | unit tests moved over |
| C3 | The tuner's 980-line node split into node, run state machine, ID, rules, gate | size, thin node | medium | tuner tests moved over |
| C4 | Two logger severities at one call site (a known rclpy abort, found in the source) not carried over | bug | none | node test |
| C5 | Research only parts stay out: scorecard and recorder tools (kept as test tools, see Tests) | not run on the rover | none | review |

### Behavior

| ID | Change | Why | Check |
|---|---|---|---|
| B1 | None in `classic` mode, which stays the default on every target | keep what works | characterization, parameter dump equal apart from new keys, all suites |
| B2 | `control_mode: dynamic` turns on the add-ons that `dynamic.yaml` enables | the requested switch | unit, node, mock and Gazebo runs |
| B3 | With `gain_changes: true` a set parameter call changes a gain while running, checked like a start value, applied without a bump | the tuner applies gains | node test |
| B4 | Real rover: `dynamic` off and the tuner's `apply: false` in `real_drive.yaml` until a bench session signs it off | nothing on the rover without proof | review |

## Removed

None.

## Stays the same

`classic` loops, gains, limits, timeouts, the e-stop and stale input paths, every adapter, every topic in use.

## Not doing

- GPS simulation and the Unity test bed and slope scripts: separate Unity work, after this port.
- The steering estimator of the source: the boards already filter the steering angle.
- Anything on hardware. A bench plan follows (`field:session`).

## Questions

| Question | Recommendation |
|---|---|
| Which add-ons does `dynamic` turn on by default? | slope term with calibration, steering observer, slip detector and the CBF guard, as the source's tests recommend; drive observer off |
| Retreat (backing down on overload) | off, as in the source: navigation owns backing out |
| `gain_changes` on the real rover | false, true only for a tuning session |

## Tests

What exists today, and what this port adds. Every suite is under `src/tests/<layer>/controls/mobility/rover_drive_control/`
unless named.

| Kind | Exists today | Added |
|---|---|---|
| unit | PID, controller, stale wheels, steering modes, odometry, limits parity, health | every `dynamic/` part (from the source's 52 tests), the PID hooks (bit identity with defaults, 2-DOF, friction, predictor), the tuner (from 39 tests), settings refuse bad values |
| ros | contracts, parameters, nodes, stale inputs, e-stop | mode switch at start, `dynamic.yaml` keys known, guard and slip messages published, gain change refused in classic and accepted with `gain_changes`, tuner node with a fake plant |
| rostest | launch files start | `control_mode:=dynamic` and `autotune:=true` launch |
| system | mock graph, wiring, rates, frames, stop | the new topics in `expectations.yaml` for dynamic mode |
| `rover_msgs` | message checks | the five messages |
| sim (Gazebo) | stability suite, scripted drive, goal | scripted drive and stability suite in `dynamic` mode, as good or better than `classic` |
| offline harness | none | the source's batch checks as test tools in `src/tests/tools/`: tuner over 1200 plants (0 unsafe accepts), guard false positives over 1200 drives (0), slope and observer simulations |
| Unity | parity of `MobilityPid.cs` | parity with the new inputs |

Edge cases the tests must cover:

- NaN and inf inputs, and a stale IMU
- an e-stop during a tuning run, and a run asked for while the rover moves (refused)
- gains out of bounds
- a guard report while braking: braking keeps its full duty
- a mode change while the stack runs: refused, the mode is read at start

## Result

In progress. Done so far, each checked against the source on the same random inputs, bit for bit:

| Part | Check |
|---|---|
| PID options (S6) and `MobilityPid.cs` (S7) | 120,000 steps equal to the PID before the port with the options off; Unity parity 0 difference in 6 cases, 2 of them with every option on |
| `dynamic/load/`: slope estimator, slope term, calibrator, observer | 120,000 to 240,000 random steps each |
| `dynamic/safety/`: CBF filter, park supervisor | 225,000 steps x 8 joints, all four joint states and 5,332 events |
| `dynamic/slip/` | 200,000 steps, and a stuck rover |
| `dynamic_loops.py`, the whole tick | 120,000 steps x 8 joints against the source controller, every alarm path |

Different from the layout above:

- The guard is the CBF filter only. The source wrote it as the replacement for its older stall guard
  (probe, retry, blocked), so `stall_guard.py` is not carried over.
- The overload retreat is not carried over: the source turns it off with the CBF filter, and navigation owns
  backing out. The parked retrace stays, as the plan says.
- Learning the centre of gravity height is not carried over: off in the source, and it gave no usable value.
- More, smaller files than listed, for the size rules. `load/` also holds `slope_term.py` and `vector3.py`.
  `safety/` holds `cbf_settings.py`, `driven_path.py`, `park_retrace.py` and `rules/` (joint state, measured
  current, traction, roll-away, reports). `dynamic/terrain.py` holds the IMU side the source kept in its node.
- `WheelController.update` takes `post`, the filter's hard rule after each drive loop; unused it changes nothing.
- `rover_drive_control` gets an exec dependency on `python3-numpy` (the observer's gain).
- `dynamic.yaml` values marked "estimate" follow from the motor data and await the bench: the guard's
  ratings and the steering observer's model.

Node wiring (S1, S2, S3, S8, B1 to B3):

| Part | Check |
|---|---|
| `control_mode` in `loops.yaml`, `control_mode:=` of `mobility.launch.py` (default `file`: the files decide) | launch unit tests; dynamic refused with Unity setpoint mode and with `remote: true` |
| `dynamic.yaml` loaded after `loops.yaml` for `wheel_controller` (`EXTRA_FILES` of `settings.py`), read in both modes | parameter tests; a bad value stops the dynamic mode by name |
| IMU on `imu/data`, turned into `base_link` axes by the fixed transform from its frame | node test |
| measured currents from `WheelFeedback` into the guard (NaN: no sensor) | node test |
| `mobility/guard`, `mobility/slip`, `mobility/slope`; the guard's values per joint on `mobility/diagnostics` and in each wheel's row of `mobility/health` | node and unit tests, wiring expectations |
| `gain_changes`: a set gain checked like a start value and applied to every loop of its group without a jump; refused when false | node tests |
| mock scripted drive | classic PASS; dynamic PASS, steering p95 0.11 to 0.17 deg against 0.11 to 0.52 in classic |

Auto tuner (S5, C3):

| Part | Check |
|---|---|
| `tuning/model`, `tuning/checks`, `tuning/gate`: fit, SIMC, gate, candidate search, observer gate | equal to the source on 24 synthetic plants (fit values, reasons, gains, metrics), 15 unit tests |
| `tuning/run` and `autotune_node.py`: the run phases, the fits, apply, verify, rollback, report | node tests; a whole run on the mock through `wheel_controller`: PASS in 58 s |
| `configs/mobility/nodes/autotune.yaml`; `autotune:=true` of `mobility.launch.py` (in place of `swerve_kinematics`, `gain_changes` true); `real_drive.yaml`: `apply: false` | launch and parameter tests |

Different from the source: the tuner reads and sets the gains through `wheel_controller`'s parameters and
the drive state from `mobility/state` (the source had JSON topics for both); it refuses Unity setpoint
mode and `control_mode:=dynamic`; the steering identification ramps are 0.4 and 0.8 rad/s (the new
steering motor turns 1.63 rad/s at most); `rover_drive_control` gets an exec dependency on `python3-scipy`
(the fit's filter and 1-D search).

Offline batches (`src/tests/tools/drive_harness/`, tests in `src/tests/tools/tests/test_drive_harness.py`).
They run the real classes with the rover's own files, against a true plant that differs from what the code assumes (battery
20 to 26.5 V, winding 0.8 to 1.3 x, delay, 20 Hz held feedback, noise):

| Batch | Result |
|---|---|
| `guard_batch.py`: the safety guard over random driving, 400 normal and 100 overload cases | 0 false alarms in 276 normal cases, 100 of 100 overloads found (median 5.3 s, longest 78 s); 20 of 124 wall and curb cases alarm, as the plan expects |
| `tuner_batch.py`: the tuner on 200 drive and 200 steering plants | 0 unstable and 0 unsafe accepts (gains x 2 still settle); drive 200 accepted, steering 125 accepted and 75 refused, mostly for predicted overshoot, the `kr` bound and the perturbed margin |

The source's slope, observer and traction simulators (`dynamic_slope_sim`, `eso_sim`, `traction_sim`) are not carried over:
their parts are equal to the source bit for bit (see above) and are covered by the unit tests; they await a Unity test bed.

Steering guard (decision of 2026-12-11): `parts.steer_guard` in `dynamic.yaml` is off. The CBF filter runs on the drives only. On
steering it holds a wheel on target at about 4 A in Gazebo against a continuous rating of 2.5 A that is an estimate, so over the
20 scenarios of the flat suite its heat budget ran out and it cut the steering (`spot_cw`, `crab_diagonal`); alone from a cold
start both pass in dynamic mode. The issue, the cost of ignoring it and the six steps that settle it are in section 6 of
`docs/hardware/drive_parameters.md`. Not carried over from the source: the old stall guard, the overload retreat, the learning of the
centre of gravity height, the standalone ADRC, and the slope, observer and traction simulators.

Gazebo and the test report: [2026-12-11-mob-dynamic-control](../test-reports/2026-12-11-mob-dynamic-control.md). Dynamic mode stays off
on the rover until the steering rating is measured and the traction rule has a filtered ground speed: the guard's drive overloads in
Gazebo came from that rule (section 7 of the drive parameters guide), which is now off.
