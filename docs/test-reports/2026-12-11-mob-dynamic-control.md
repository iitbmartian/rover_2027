# Test report: the dynamic drive mode and the auto tuner

Change: `rover_drive_control` gets a second control mode (`dynamic`) and the PID auto tuner, behind `control_mode` and
`autotune:=true`. Plan: [rover_drive_control_modes](../porting/rover_drive_control_modes.md).

## What was tested

| | |
|---|---|
| Base | branch `mob-dynamic-control`, from `teleop-f310` at `126c829` |
| Commit of the run | `ca18d2e`, tree `b1398929a4e4` (the plan's Result text and this report were added after it) |
| Machine | the development laptop, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, no container |
| Dates | 2026-12-10 and 2026-12-11 |

## Change areas

| Area | What verifies it |
|---|---|
| Motor calibration (`rover_motors.yaml`, gains, limits) | parameter dump compare (78 intended differences), the tests that pin literals, the Gazebo and mock runs below |
| PID options (`pid/`), `MobilityPid.cs` | the new PID with its options off equals the old one bit for bit on 120,000 random steps; Unity parity tool, 6 cases, worst difference 0 |
| `dynamic/` parts, `DynamicLoops` | each part equals the research code bit for bit on random inputs (120,000 to 240,000 steps each, the whole tick over 120,000 steps x 8 joints); 62 unit tests |
| Node wiring, health, launch, messages | node tests, launch tests, parameter tests, wiring expectations, message test, `rover check` |
| Auto tuner | equal to the research code on 24 synthetic plants; 15 unit tests; a whole run on the mock through `wheel_controller` |
| Offline batches (`src/tests/tools/drive_harness/`) | 5 unit tests of the tools, and the two batches below |

## Results

| Run | Result |
|---|---|
| `rover test` (all stages, whole repository) | 2387 tests, 0 failed, 48 skipped (CAN tests need `vcan0`), 13 min |
| `rover check` | 0 problems in every rule |
| Mock scripted drive, `classic` | PASS |
| Mock scripted drive, `control_mode:=dynamic` | PASS (steering p95 0.11 to 0.17 deg; classic 0.11 to 0.52 deg) |
| `guard_batch.py`, 400 normal and 100 overload cases | 0 false alarms in 276 normal cases; 100 of 100 overloads found (median 5.3 s, longest 78 s); 20 of 124 wall and curb cases alarm |
| `tuner_batch.py`, 200 drive and 200 steering plants | 0 unstable and 0 unsafe accepts; drive 200 accepted, steering 125 accepted and 75 refused |

### Gazebo (`rover test sim --report`, `classic`)

| | Before the change | Calibration only | This branch |
|---|---|---|---|
| Tests passed / failed | 4 / 3 | 5 / 2 | 5 / 2 |
| Flat stability suite, failed checks (8 allowed) | 10 | 9 | 9 |
| Bars world | 4 (3 allowed) failed | passed | passed |
| Goal test | failed | failed | failed |

### Gazebo, `control_mode:=dynamic` (`mobility.launch.py`, single runs)

| World | Failed checks | Allowed |
|---|---|---|
| Flat | 7 (the 5 `explicit_*`, and `crab_diagonal` steering at 4.4 deg and heading); no guard event | 8 |
| Bars | 2 (`ackermann_over` steering at 6.5 deg and progress); 2 guard `overload` events | 3 |

Both after the fix below (drive traction off, drive speed model corrected). Before it: flat 8, bars 2 with the wheels at half speed
and 8 or more guard `overload` events.

## Failures

| Failure | Cause | Introduced here? |
|---|---|---|
| Flat suite over its mark (9 against 8) in `classic` | the five `explicit_*` motion checks (the test expects the wheels at the aim it set, they come out at about 0 deg), and marginal steering tracking at about 3 deg | No: 10 failed before any change |
| Goal test | an extra `goal_cancel` publisher on `cmd_vel_nav` (wiring, not the drive) | No |
| `spot_cw` and `crab_diagonal` in a long dynamic run | the guard on the steering joints used up its heat budget (a held wheel draws about 4 A against an estimated 2.5 A rating) and cut the steering; alone from a cold start both pass | Yes, in dynamic mode only; fixed by `parts.steer_guard: false`, see section 6 of [drive_parameters](../hardware/drive_parameters.md) |
| `crab_diagonal` wheel speed, `ackermann_over` in dynamic mode | the guard reported `overload` on the drives at low heat (0.03 to 0.38): the traction rule took its ground speed from the slip detector's IMU reference, which read the rover as sliding back, and cut the drive push to 0; roll-away then asked for push the window did not allow | Yes, in dynamic mode only; fixed by `guard.drive.traction: false` and the corrected drive speed model (section 7 of [drive_parameters](../hardware/drive_parameters.md)); 2 alarms remain in the bars world, where the 30 A `i_peak` (duty 0.5 at standstill) is below what a bar needs |

## Not run

| Item | Why |
|---|---|
| Coverage | not measured for this change |
| Ledge world and the goal test in `dynamic` | the goal test fails in `classic` for an unrelated reason; ledge was run in `classic` only |
| Unity | the Unity motor model is still the old one; only `MobilityPid.cs` parity was run |
| The rover | a person runs it: the steering ratings, the board current scales and the CAN delay are open (section 5 of the drive parameters guide) |
| Repeats of the Gazebo runs | each dynamic run is a single run; flat steering p95 values move by 1 to 2 checks from run to run |
| Full `rover test` after the traction fix | only the suites that read `dynamic.yaml` were rerun (drive control unit and ROS, bringup parameters, configs) |

## Reproduce

```bash
rover test                          # all stages
rover check
rover test sim --report             # Gazebo, classic
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true gui:=false world:=flat.sdf control_mode:=dynamic
ros2 run rover_tests stability_test.py --suite flat
python3 src/tests/tools/drive_harness/guard_batch.py --n 400 --tp 100
python3 src/tests/tools/drive_harness/tuner_batch.py --n 200
```
