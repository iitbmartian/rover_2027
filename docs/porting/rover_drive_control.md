# Port plan: mobility

Status: approved on 2026-11-30

## Summary

One drive stack for the four wheel steer rover: `cmd_vel` becomes steering angles and wheel speeds, eight PID
loops make a motor effort, and a thin adapter per target turns that into motor commands. Mock, Gazebo, the real
rover and later Unity use the same code. It replaces the simulator's own drive programs, so the repository has
one steering solver, one PID and one teleop. The old code works (scripted drive passed 11 of 11 segments in
mock, Gazebo and with simulated real wheels), but bad input can command full drive and the brake can be lost.
The auto tuner is not part of this port.

## Before and after

| After | Holds |
|---|---|
| `interfaces/rover_msgs` | also the two wheel feedback messages |
| `controls/mobility/rover_drive_kinematics` | the one steering solver and wheel odometry maths |
| `interfaces/rover_drive_io` (new) | what every adapter shares: base node, topic helpers, motor model |
| `controls/mobility/rover_drive_control` (new) | PID and controller, steering, controller and odometry nodes, mock adapter |
| `controls/rover_teleop` | the one teleop, with brake, speed scale and joystick |
| `wheel_joints` of `hardware/joints/rover_joints` | real rover adapter, steering estimator |
| `simulation/rover_gazebo` | Gazebo adapter, suspension node, worlds. No drive logic of its own |
| `bringup/rover_bringup` | `mobility.launch.py`, the same four nodes for every target; `sim.launch.py` starts the simulator and its joints, and the controls are a launch of their own |

## Stages

1. Bring the stack in beside the old drive programs and fix its faults. **Checkpoint: you review.**
2. Switch the simulator, teleop and navigation to it, then remove the old drive programs.

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | Split into the packages above | a group may not depend on another group | medium: many moves | `rover check`, demos |
| S2 | Wheel messages into `rover_msgs` | one place for messages | type name changes | node tests |
| S3 | One steering solver: the new one, with spot added. Geometry and joint names from `rover_description` | two solvers, two copies of the geometry | high: simulator drives differently | recorded outputs, stability suite |
| S4 | One teleop: `rover_teleop` gets brake, speed scale and joystick. Its speeds stay | two keyboard teleops | medium | teleop tests |
| S5 | Gazebo is driven through the adapter and the PIDs; tune the gains | same code as the real rover | high | stability suite no worse than today |
| S6 | Navigation and the pipeline use the new stack; one mode topic, `mobility/steer_mode` | two topic names today | medium | goal check as today |
| S7 | Scripted drive into `rover_tests` as the acceptance test, mock run in CI | nothing checks the whole loop | low | passes as the baseline |
| S8 | Contracts, parameter files and tests per repository rules | rules | low | `rover check` |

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
| B4 | A starting teleop does not release the brake | it does today | node test |
| B5 | A restarted node learns that the brake is on | it starts without it | node test |
| B6 | Bad parameters and gains are refused by name | crash or accepted | fault test |
| B7 | A clock that jumps back counts as stale | old input looks new (read from code) | fault test |
| B8 | After release the rover waits for a new command, and a navigation goal is cancelled | it carries on by itself | node and sim test |
| B9 | BRAKE and RELEASE button in the teleop window, `X` still works | only a key today | by hand |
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

Stages 1 and 2 are merged into main (PRs #13 and #16). The notes below are in the order they were written, so
earlier open points may be closed further down.

| ID | State | Evidence |
|---|---|---|
| S1, S2, S7, S8 | done | build, repository rules, contract and parameter tests |
| S3 | done, old solver removed | same outputs as the source for the other three modes |
| S4 | options added, keyboard defaults unchanged | teleop tests |
| S5, S6 | done: the simulator and navigation use the new stack | acceptance drive, stage 2 checks below |
| C1, C2 | done | shutdown tests |
| B1 to B7 | done | fault and node tests |
| B8 | done, including cancelling a navigation goal | node test, live check |
| B9 | done | window tested hidden, not clicked by hand |
| B10 | done | solver tests, demo segment in mock, bench and Gazebo |
| B11 | done | solver test |

Tests: none failing. Acceptance drive passed in mock, with simulated real wheels, and twice in
Gazebo on flat ground; the parked hold passed in mock.

Added beyond the list, to be confirmed in review:

- a release within 0.7 s of the last brake press is ignored, so a double click cannot release it
- the joystick uses the teleop's speeds, so it aims slower than the source joystick did, and it offers spot
- in this stage the old simulator drive node does not know the brake; it only gets zero from the teleop
- found in review, fixed: the teleop window ignored the first press of a drive key after Space, a mode switch or
  brake

Not done: nothing on the real rover, no real joystick, nobody has watched it drive. The CAN bus tests
(`test_can_bus.py`, the wheel chain test) need a `vcan0` interface and skip where there is none. CI does not
create one, so the safe frame tests of the real rover path do not run there, only on a machine with `vcan0`.

### Stage 2 checks

| Check | Before | Stage 2 |
|---|---|---|
| tests | | none failing |
| stability, failed checks: flat, ledge, bars (pass marks 8, 0, 3) | 4 to 5, 0, 3 | 2, 0, 2 to 3 |
| acceptance drive in Gazebo | passed | passed |
| goal 2.4 m ahead: distance, sim time, largest estimate error | 0.11 m, 11 s, 0.02 m | run 1: 0.40 m, 20 s, 0.26 m. Run 2: not reached, 1.47 m |
| brake during a goal | | goal cancelled; the rover still moved at 0.39 m/s 4 s later (0.62 before) |

Added beyond the plan, to be confirmed: the drive controllers start only after the suspension holds, otherwise the
motors twist the free suspension and that pose is kept (9 failed checks on the bars in 3 of 4 runs).

### Navigation investigation

Cause 1, fixed: the wheel speed loop is unstable when its loop delay passes about 15 ms (wheel inertia 0.11 kg m2).
With the autonomy stack loaded it oscillated after the first turn and went on with a zero command (rear wheels
+-6 rad/s, torque +-40 Nm), so wheel odometry was wrong and the wheels slipped. Fixed for the simulator: the
controller runs on each feedback message, the adapter applies an effort as it arrives, drive kp 0.1 to 0.05.
Under the full stack the wheels are then steady.

Cause 2, open: the full stack overloads the 12 core test machine (load 22 to 35; joint data gaps over 150 ms).

| Goal 2.4 m ahead, with fix 1 | Result |
|---|---|
| full speed, three runs (kp 0.05, ki 0.3) | 0.21 m passed, 0.61 m failed, timeout failed |
| simulator at 0.4 of real time, one run | 0.08 m in 10.9 s (old 0.11 m, 11 s), estimate error up to 0.49 m (old 0.02 m) |

With the final gains (kp 0.05, ki 0.6) the goal runs were not repeated. Measured with them: flat 3, ledge 0,
bars 3 and 2, acceptance drive passed, no wheel oscillation under the full stack. Tests: none failing. Braking on a brake in the simulator: from 0.17 m/s stopped within 1 s, rolling 9 mm.

Still open: the CPU load (every Python node handles the 1 kHz simulator clock; the drive stack adds three such
nodes), and why the estimate error stays larger than before even without the overload. Not to be merged until a
goal run passes reliably at full speed.

### After the relay fix

The estimation relays no longer follow `/clock`, which freed much of the processor.

| Check | Result |
|---|---|
| goal 2.4 m, three runs | 3 of 3 reached: 0.11 to 0.16 m, 14 to 16 s, largest estimate error 0.20 to 0.35 m (before the switch: 0.11 m, 11 s, 0.02 m) |
| stability: flat, ledge | 6, 0 (pass marks 8, 0) |
| stability: bars, three runs | 4, 4, 3 (pass mark 3) |
| scripted drive | passed |
| brake during a goal | goal cancelled, rover stopped, moved 2 mm after release |
| tests | none failing |

Open: bars is one check over in two of three runs; the estimate is less accurate and goals are slower than
before the switch.

### Fixes after that (2026-12-01)

Root cause of the slow and failed goals: in Gazebo the motors' back-EMF was calculated in the adapter from a
speed already some milliseconds old. On a busy computer this made the drive wheels oscillate, and the rover
crept further than the wheels reported. The suspension hold, also over topics, shook the same way.

- The back-EMF is now joint damping in the robot model, from the motor values in `gazebo_mobility.yaml`.
- The suspension joints got extra damping (`rover_gazebo/config/model.yaml`).
- State estimation reads `mobility/joint_states`, so it works on mock and the bench rover, not only Gazebo.
- Estimators, navigation and teleop follow `names.yaml`. Every teleop keeps to its target's top speed.

| Check | Result | Before the switch |
|---|---|---|
| goal 2.4 m | 8 of 8: 0.06 to 0.13 m in 10.6 to 11.0 s | 0.11 m, 11 s |
| largest estimate error | 0.013 to 0.033 m | 0.019 m |
| brake during a goal | twice: cancelled, stopped, no motion after release | no brake |
| stability: flat, ledge | 7, 0 (pass marks 8, 0) | 4 to 5, 0 |
| stability: bars, two runs | 4, 4 (pass mark 3) | 3 |
| scripted drive, three runs | 2 passed; 1 failed on the left arc (steering 3.6 deg, limit 3) | passed |
| tests | none failing | |

Open: bars is one check over, and the left arc of the scripted drive is close to its limit. Both depend on the
suspension damping: at 200 bars gave 3 and 3, but the arc failed. A suspension hold with less delay (a C++
controller in place of the Python node) should remove the compromise; it needs its own approval.

### Suspension hold in C++ (2026-12-01)

The Python suspension node held the rockers over topics. On a busy computer its torques arrived late
and shook the suspension, so joint damping had been added as a compromise (30), which cost the left arc
and still left bars stability one check over.

Now the hold is a C++ controller, `RockerHoldController` (`rocker_coupling_controller`), that runs
inside the simulator's own control loop. It reads the rocker joints and writes the torques directly,
with no topic between. The law is the same, in `include/rover_gazebo/rocker_coupler.hpp`, with unit
tests in `test/test_rocker_coupler.cpp`.

- Removed: `rocker_coupling_node.py`, `suspension.py`, `joint_sample.py` and their Python tests.
- Settings moved from `rover_control.yaml` to `controllers.yaml`.
- The topic `rocker_coupling_controller/commands` is gone. The controller publishes `holding` once the
  rest pose is captured, and the launch file starts the drive controllers on it.
- `stiffness`, `damping`, `max_torque`, `max_torque_rate` and `velocity_filter_tau` can be changed while it
  runs. Changing a setting that is only read at start is refused.
- A reading that is not finite keeps the last torque.

Measured on this controller, laptop otherwise idle (pass marks unchanged):

| Check | extra damping 0 (kept) | extra damping 30 |
|---|---|---|
| scripted drive, three runs | 2 passed, 1 failed on the left arc (3.6 deg, limit 3) | 3 failed on the left arc (3.5 to 4.0 deg) |
| stability: bars | 4 failed checks (limit 3) | 4 |
| goal 2.4 m | 0.09 m in 10.8 s, estimate error 0.029 m | 0.12 m in 10.7 s |
| brake during a goal | passed | passed |

It is about as good as the Python node with damping 30, not better: bars is still one check over, so the
topic delay was not the only cause. The launch file's wait for `holding` failed when the topic did not
exist yet and started the drive controllers early. It now names the message type and waits.
The bars and goal runs at 30 predate that fix; the wait held in both.
