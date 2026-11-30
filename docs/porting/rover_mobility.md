# Port plan: mobility

Status: approved by Ram Singhal on 2026-11-30

## Summary

One drive stack for the four wheel steer rover: `cmd_vel` becomes steering angles and wheel speeds, eight PID
loops make a motor effort, and a thin adapter per target turns that into motor commands. Mock, Gazebo, the real
rover and later Unity use the same code. It replaces the simulator's own drive programs, so the repository has
one steering solver, one PID and one teleop. The old code works (scripted drive passed 11 of 11 segments in
mock, Gazebo and with simulated real wheels), but bad input can command full drive and the e-stop can be lost.
The auto tuner is not part of this port.

## Before and after

| After | Holds |
|---|---|
| `interfaces/rover_msgs` | also the two wheel feedback messages |
| `interfaces/rover_kinematics` | the one steering solver and wheel odometry maths |
| `interfaces/rover_drive_io` (new) | what every adapter shares: base node, topic helpers, motor model |
| `controls/rover_mobility` (new) | PID and controller, steering, controller and odometry nodes, mock adapter |
| `controls/rover_teleop` | the one teleop, with e-stop, speed scale and joystick |
| `hardware/rover_mobility_can` (new) | real rover adapter, steering estimator, simulated wheels for bench tests |
| `simulation/rover_gazebo` | Gazebo adapter, suspension node, worlds. No drive logic of its own |
| `bringup/rover_bringup` | `mobility.launch.py`; the simulator and pipeline launches use it |

## Stages

1. Bring the stack in beside the old drive programs and fix its faults. **Checkpoint: you review.**
2. Switch the simulator, teleop and navigation to it, then remove the old drive programs.

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | Split into the packages above | a group may not depend on another group | medium: many moves | `./rover check`, demos |
| S2 | Wheel messages into `rover_msgs` | one place for messages | type name changes | node tests |
| S3 | One steering solver: the new one, with spot added. Geometry and joint names from `rover_description` | two solvers, two copies of the geometry | high: simulator drives differently | recorded outputs, stability suite |
| S4 | One teleop: `rover_teleop` gets e-stop, speed scale and joystick. Its speeds stay | two keyboard teleops | medium | teleop tests |
| S5 | Gazebo is driven through the adapter and the PIDs; tune the gains | same code as the real rover | high | stability suite no worse than today |
| S6 | Navigation and the pipeline use the new stack; one mode topic, `mobility/steer_mode` | two topic names today | medium | goal check as today |
| S7 | Scripted drive into `rover_tests` as the acceptance test, mock run in CI | nothing checks the whole loop | low | passes as the baseline |
| S8 | Contracts, parameter files and tests per repository rules | rules | low | `./rover check` |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | Shared runner and parameter guard | own copies; shutdown can hang with simulated time | low | shutdown tests |
| C2 | Remove unused names and wrong comments; short READMEs, keep the electronics interface and open hardware questions | stale | none | review |

### Behavior

B1 to B6 were reproduced on the old code.

| ID | Change | Why | Check |
|---|---|---|---|
| B1 | A non finite joystick axis counts as zero | drives 2.2 m/s in reverse | fault test |
| B2 | A non finite effort command gives zero | the last effort stays applied | fault test |
| B3 | A non finite feedback value is not fresh | winds up to full effort | fault test |
| B4 | A starting teleop does not release the e-stop | it does today | node test |
| B5 | A restarted node learns that the e-stop is on | it starts without it | node test |
| B6 | Bad parameters and gains are refused by name | crash or accepted | fault test |
| B7 | A clock that jumps back counts as stale | old input looks new (read from code) | fault test |
| B8 | After release the rover waits for a new command, and a navigation goal is cancelled | it carries on by itself | node and sim test |
| B9 | STOP and RELEASE button in the teleop window, `X` still works | only a key today | by hand |
| B10 | Spot turn in the new stack | so it is not lost | solver tests, demo segment, real rover untested |
| B11 | In the simulator the wheels keep their angle when stopping | the old solver turns them straight | stability suite |

## Removed

| What | It did | Why it can go |
|---|---|---|
| **`explicit_pid` mode** and teleop key `5` | explicit driving with PID motor control | `explicit` now uses PID (approved) |
| its sync and body turn corrections | extra corrections, off by default | off today (approved) |
| `rover_kinematics_node`, `control_node`, their settings | the simulator's own drive programs | replaced by the new stack |
| `steer_controller`, `wheel_controller` | simulator only position and speed control | nothing uses them after S5 |
| old steering solver | five mode solver | S3 keeps one; four modes stay |
| `geometry.yaml`, built in geometry | wheel positions | from `rover_description` |
| the new code's own keyboard teleops | drive by keyboard | S4 |

The rocker suspension node stays.

## Stays the same

PID maths, all new stack gains for mock and the real rover, speed and turn limits, arming and timeouts, the
real rover protocol and command order, estimator settings, the worlds.

## Not doing

- Unity: ported when the full Unity files are available. It will use the same stack through its own adapter.
- The PID auto tuner.
- The electronics CAN packages. The real rover still needs their messages in a sourced workspace.
- Anything on hardware. No command watchdog on the electronics side, a silent wheel board looks alive, several
  encoder numbers are guesses, and there is no hardware e-stop in this code.

## Questions

None open.

## Result

Filled after implementing.
