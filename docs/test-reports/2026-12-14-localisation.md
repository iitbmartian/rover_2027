# Test report: localisation filters and their comparison tests

## What was tested

| Item | Value |
|---|---|
| Commit | `8df0a66` |
| Tree id | `b18d5a5a7ff4af3b5e5720e0f194f5674a896110` |
| Base | `origin/main` at `c14b4e6` |
| Machine | Intel Core Ultra 7 155H, 22 threads |
| System | Ubuntu 24.04, ROS 2 Jazzy, on the machine itself (no container image) |
| Date | 2026-12-14 |

The simulator tests ran on `0c223d9`, which has the same tree id.

## Change areas

| Area | Verified by |
|---|---|
| `src/autonomy/rover_localisation` | unit, ros2, one Gazebo comparison run |
| `src/bringup/rover_bringup` | unit, ros2, simulator |
| `src/description/rover_description` | ros2, simulator |
| `src/simulation/rover_gazebo` | unit, ros2, simulator |
| `src/tests` | unit, ros2 |

## Results

| Stage | Passed | Failed | Skipped | Time |
|---|---|---|---|---|
| lint | passed | | | |
| build | 35 packages | 0 | | |
| unit, Python | 1427 | 0 | 1 (one file is enough, or the contract describes the sim file) | 78 s of tests |
| unit, C++ | 328 run | 0 | 3 (no `vcan0` interface) | stage 74 s |
| ros2 | 836 | 0 | 38 (35 no `vcan0` interface, the rest as above) | 797 s of tests |
| simulator, `rover_bringup` | 5 | 2 | 0 | |

Localisation packages:

| Package | Unit passed | ros2 passed |
|---|---|---|
| `localisation_testing` | 115 | 1 |
| `rover_localization_base` | 36 | 44 |
| `rover_ekf` | 18 | 1 |
| `rover_ukf` | 18 | 1 |
| `rover_ukf_custom` | 8 | 16 |
| `rover_aekf` | 9 | 16 |
| `rover_aekf_paper` | 8 | 16 |
| `rover_histogram_filter` | 8 | 17 |

### Gazebo comparison run

`empty_world`, `noisy_wheels_imu`, 20.4 m driven, headless. One run with random noise, so the numbers vary between runs.

| Filter and wheel input | Position rms m | Final m | Yaw deg | Speed m/s |
|---|---|---|---|---|
| EKF, individual wheels | 0.775 | 0.472 | 4.6 | 0.219 |
| EKF, wheel odometry | 0.112 | 0.036 | 1.1 | 0.056 |
| Adaptive EKF, individual wheels | 0.515 | 0.488 | 7.1 | 0.062 |
| Adaptive EKF, wheel odometry | 0.101 | 0.115 | 0.1 | 0.043 |
| Histogram, individual wheels | 0.239 | 0.187 | 8.8 | 0.069 |
| Histogram, wheel odometry | 0.326 | 0.180 | 7.4 | 0.063 |

## Coverage

Total of unit and ros2: 82.1%. No result of `main` was there to compare with.

Changed lines: **73.3% of 2198 statements, 90% is required, so the coverage check fails.** Most of the lines that did
not run are in `localisation_testing`: the scripts and modules that drive a running simulator (`sim_compare.py`,
`compare.py`, `run_case.py`, `running.py`, `compare_in_sim.py`, `sim/`), parts of the window (`gui.py`), and the node
script `noisy_wheel_odometry.py`.

## Failures

| Failure | Cause | From this change |
|---|---|---|
| coverage check | changed lines below 90% | yes |
| `test_the_stack_reaches_a_goal` | `goal_cancel` also publishes `cmd_vel`, the check allows `collision_monitor` alone | no, `main` at `c14b4e6` fails the same way |
| stability suite, flat ground | 11 failed checks, at most 8 allowed | no, `main` at `c14b4e6` also has 11 |

## Not run

| Item | Why |
|---|---|
| CAN tests that need `vcan0` | no `vcan0` interface on the machine |
| recorded bag | none used |
| hardware | a person runs it on the rover |
| Unity runs | Unity was not started |
| firmware | no firmware change |

## Reproduce

```bash
tools/rover build
tools/rover test lint
tools/rover test coverage
tools/rover test unit
tools/rover test sim --report
python3 -m localisation_testing.run_case --kind sim --world empty_world --setup noisy_wheels_imu --name run \
  --out <folder> --algorithm ekf aekf histogram --wheel-input individual_wheels wheel_odometry
```
