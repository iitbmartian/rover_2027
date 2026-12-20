# Port plan: rover_gazebo

Status: approved on 2026-11-29

## Summary

The Gazebo simulation of the rover: the robot model, worlds, controllers, a node that turns `cmd_vel` into four
steering angles and wheel speeds in five steering modes, nodes that hold the rocker suspension, a per-joint PID
mode, keyboard teleop and a stability test. It works, but it is one package doing four jobs, bad input can
command full speed or torque, and it carries a lot of repeated
code and history. It is a large port, about 11,000 lines
including worlds, model and documents.

## Before and after

Before: one `rover_gazebo` package holding everything, a launch file kept elsewhere, and a patched
`gz_ros2_control`.

After:

| Package | Holds |
|---|---|
| `description/rover_description` | robot model, meshes, geometry data, model generators |
| `controls/mobility/rover_drive_kinematics` | driving maths for the five modes and input limits, no ROS |
| `common/rover_node_kit` | node runner (clean shutdown) and parameter helpers |
| `controls/rover_teleop` | keyboard teleop, usable on the real rover too |
| `simulation/rover_gazebo` | worlds, bridge and controller config, the drive, suspension and PID nodes |
| `simulation/gz_ros2_control` | the patched upstream package |
| `bringup/rover_bringup` | `sim.launch.py` |

Topics and node names stay as they are.

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | Model into `description/rover_description` | autonomy and controls need frames and geometry, and may not depend on simulation | low | model expands, link tree is sound |
| S2 | Driving maths into `controls/mobility/rover_drive_kinematics` | real mobility needs the same maths | low | compared with the recorded outputs |
| S3 | Shutdown and parameter helpers into `common/rover_node_kit` | teleop and simulator nodes both need them | low | shutdown tests |
| S4 | Teleop into `controls/rover_teleop` | it is not simulator code | low | key logic tests |
| S5 | Suspension, PID and limit logic in plain modules, thin nodes | cannot be tested inside nodes today | low | unit tests, recorded outputs |
| S6 | Simulator launch into `rover_bringup`, `rover sim` (teleop from the same command at first; now `teleop.launch.py` and `mobility.launch.py` are separate launches) | the launch file is not part of the package, and nobody can start it | low | spawn and drive test |
| S7 | Parameters in YAML, `use_sim_time` set by the launch file | per the structure rules | low | every key declared by its node |
| S8 | Keep the stability suite as `sim` tests, `measure_rover` beside it | the only full check of driving behavior | low | no worse than the old code on flat, ledge and bars |
| S9 | Keep the patched `gz_ros2_control` | without it the joints stay limp after the PID mode | medium: upstream code to maintain | drive test after switching modes |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | Delete the `mimic` suspension mode: `rocker_hold_node`, its controller file and launch options | the suspension hold (`rocker_coupling_controller`, a Python node then) does the job in the default mode, see Suspension modes | loses the tighter joint constraint | stability suite no worse than today |
| C4 | Split functions of 80 to 105 lines in the drive, PID and test code | hard to read and test | medium: could change behavior | recorded outputs |
| C5 | One shared `main` and geometry loader instead of a copy in each node | duplication | low | node tests |
| C6 | Relative service names, controller manager name as a parameter | hardcoded absolute names | low | contract test |
| C7 | Reject bad values set on a running node | nothing checks them today | low | unit tests |

### Behavior

The faults B1 to B4 were reproduced on the old code before the port.

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | A non-finite `cmd_vel` is ignored | NaN speed or yaw now drives or steers at full command | changes behavior | fault tests |
| B2 | A non-finite joint reading gives no new torque | NaN now commands full torque, in the coupling and PID nodes | changes behavior | fault tests |
| B3 | Wheels are commanded to zero on exit, also when simulated time has stopped | the last speed stays commanded | changes behavior | process tests |
| B4 | A zero or negative rate stops the node with a clear message | crashes with a division error | none | fault test |
| B5 | `suspension:=mimic` is no longer offered (C1) | see C1 | anyone using it loses it | none |

## Removed

| What | It did | Why it can go |
|---|---|---|
| `mimic` suspension mode | a second way to hold the rockers, on the Bullet engine | approved after the comparison below |
| the change log, 1,500 lines | history of edits | history, not functionality |
| Husarion world and logo | an extra third-party world | not wanted for now: no third-party worlds |
| out-of-date parts of `DESIGN` and `INTEGRATION` | notes | no longer true |

No other node, mode or tool is removed.

### Suspension modes, compared on the old code

Same drives, one run each.

| | `torque` (default, `rocker_coupling_controller`) | `mimic` (`rocker_hold_node`, Bullet engine) |
|---|---|---|
| failed checks, flat | 7 | 55 |
| failed checks, ledge | 0 | 5 |
| failed checks, bars | 3 | 4 |
| rocker error, flat, mean and worst | 3.2 and 17.9 degrees | 0.0 and 0.1 degrees |
| over obstacles | stays upright | tilts over 20 degrees and spins |

`mimic` holds the rocker joints more tightly, which is the one thing it does better. The rover as a whole drives
far worse with it. The failures cannot be split between the mode and the engine it needs.

## Stays the same

Driving behavior in all five modes, parameter defaults, topic names and types, the worlds `empty`, `flat`,
`ledge`, `bars` and `marsyard`, the explicit and explicit PID modes, the
`torque` suspension, both teleop front ends, the stability suite, `measure_rover` and the
model generators.

## Not doing

- Navigation, SLAM and state estimation launch files: they come with those packages.
- Fixing the stability failures of the old code. Measured before the port: 7 checks on flat ground (arcs shake and
  suspension error, suspension error in explicit mode at 45 degrees, shake in spot after the PID mode), 3 on the
  bars, none on the ledge. The port must be no worse than this.
- Running the model generators: they need the CAD export.
- Anything on real hardware. License fields stay `TODO`.

## Questions

None open. Decided: the new package names `rover_drive_kinematics`, `rover_node_kit` and `rover_teleop`; the
explicit PID mode and both teleop front ends are kept. Checkpoint after S1 to S6, before
the code and behavior changes.

## Result

| ID | State | Evidence |
|---|---|---|
| S1 | done | model expands, link tree sound, same model element for element after C1 |
| S2 | done | driving matches the behaviors recorded on the old code |
| S3, S4, S6, S7, S9 | done | tests, spawn and drive test in Gazebo |
| S5 | done | unit tests; suspension and PID outputs match the recording |
| S8 | done | stability suite and `measure_rover` in `rover_tests`; same results as before the split on made-up data |
| C1 | done | `mimic` removed |
| C4 to C7 | done | tests; controller manager name is a parameter |
| B1 to B4, B6 | done | fault tests, which fail on the code before the fixes |
| B5 | done | see C1 |
| Removed | done | as listed; `DESIGN` and `INTEGRATION` trimmed |

Recorded behavior: 31 of 31 scenarios match. The 5 for `mimic` went with the mode.

Stability suite, failed checks, three runs each on flat ground:

| | flat | ledge | bars |
|---|---|---|---|
| old | 4, 8, 7 | 0 | 3 |
| port | 4, 5, 5 | 0 | 3 |

The sim test's pass mark for flat is 8, the old worst case, not the 7 of a single run.

Beyond the items above: non-finite targets to the PID node are ignored too; on exit the PID node takes the
torque off the wheels only, the steering holds and the suspension coupling is left as it was; the sync and
chassis yaw gains may still be negative.

Not done: nobody has watched the rover or driven it by keyboard, nothing was tried on hardware, the model
generators were not run (they need the CAD export).
