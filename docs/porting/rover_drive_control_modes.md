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
src/interfaces/rover_msgs/msg/   DriveGuard.msg  WheelGuard.msg  WheelSlip.msg  SlopeEstimate.msg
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
| S3 | Five new messages in `rover_msgs` in place of the source's JSON strings, listed below the table | messages live in `rover_msgs` | shared area: append only, `message_check` | message test, contracts |
| S4 | `dynamic/` and `tuning/` feature folders in `rover_drive_control` | same group, one user each, no new package | low | `shape_check`, `dep_lint` |
| S5 | `autotune` node, its file `configs/mobility/nodes/autotune.yaml`, launch argument `autotune:=false` | starts only on request | medium: moves the wheels | node test, mock run |
| S6 | `PidGains` gets `ref_delay`, `ref_tau` (2-DOF), `kf`, `kf_band` (friction), `sp_k`, `sp_tau`, `sp_delay` (Smith predictor), all 0 by default; `Pid.update` gets `u_add` and `u_lim` | the hooks the add-ons and the tuner use | medium: the core loop | characterization: bit identical outputs with defaults |
| S7 | `MobilityPid.cs` gets the same | Unity holds a line-for-line copy | medium | Unity parity tool |
| S8 | Contract entries, `contract_problems`, parameter-file tests and a launch test, per the repository rules | rules | low | `rover check` |

The messages of S3:

| Message | Holds |
|---|---|
| `DriveGuard` | the whole drive: state, kind, reason, one `WheelGuard` per joint |
| `WheelGuard` | one joint: estimated current, heat, duty limit, state |
| `WheelSlip` | one wheel: slip ratio, slipping or stuck |
| `SlopeEstimate` | pitch and roll from the slope estimator, the slope gain in use |
| `AutotuneStatus` | stage, joint, result and reason of a tuning run |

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

To be filled after building.
