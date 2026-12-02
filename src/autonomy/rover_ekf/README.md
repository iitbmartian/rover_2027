# rover_ekf

Estimates the rover's motion from its four steered wheels, the IMU and optionally GPS, with
`robot_localization`.

| Node | Does |
|---|---|
| `steer_wheel_splitter` | `mobility/joint_states` to one drive and steer stream per wheel |
| `steer_wheel_relay` (as `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr`) | wheel velocity in the body frame, with optional test noise |
| `wheel_body_velocity` | one body velocity fitted to the four wheels, for the yaw rate |
| `covariance_relay` | `imu/data` to `imu_relay` with the filter's covariances |
| `ekf_filter_node`, `navsat_transform_node` | the filter and the GPS conversion of `robot_localization` |

The maths is in `wheel_split.py`, `wheel_velocity.py`, `body_fit.py` and `imu_covariance.py`, none of which
import ROS. `settings.py` reads `config/localization.yaml` for the launch files, also without ROS.

## Run

```bash
rover build
rover sim                                   # in one terminal
ros2 launch rover_ekf ekf.launch.py use_sim_time:=true   # in another
ros2 launch rover_ekf gps_fusion.launch.py                # GPS conversion alone, started by use_gps:=true
```

Every setting is in [`config/localization.yaml`](config/localization.yaml): the switches, the filter (rate,
frames, Q and P0), what each source fuses, the GPS conversion, the IMU covariances and the wheel model and noise.
No other file needs to be edited to tune the localization. Each section has its comments there.

| Section | Sets |
|---|---|
| `switches` | `use_imu`, `use_gps`, `publish_tf`, `noisy_wheels`, `high_rate`, `use_sim_time`, `gps_topic` |
| `ekf` | filter rate, timeout, frames, `process_noise_diagonal` (Q), `initial_estimate_diagonal` (P0), and any other `robot_localization` parameter |
| `sources` | the states each source fuses, its queue and `differential`, and `two_d_mode` with the IMU |
| `high_rate` | filter rate, queue size and splitter `min_dt` of `high_rate` |
| `navsat` | `navsat_transform_node`, with the IMU topic for the heading |
| `covariance_relay` | IMU topic and the covariances the filter is given |
| `steer_wheel_splitter`, `wheel_body_velocity` | rates, frames, timeouts |
| `wheels` | variance floors, `noise` of `noisy_wheels`, and `per_wheel` overrides |

A launch argument wins over the file, an empty one does not. `config_file:=<path>` uses another copy of the file.

| Argument | Does |
|---|---|
| `use_imu` | also fuse the IMU, the filter then runs in 3D |
| `use_gps` | also fuse GPS, starts `gps_fusion.launch.py` |
| `gps_topic` | `NavSatFix` input |
| `publish_tf` | filter publishes `odom` to `base_footprint` |
| `noisy_wheels` | the `wheels.noise` on each wheel, 0.5 m/s |
| `high_rate` | use every wheel sample, for feedback faster than 100 Hz |
| `use_sim_time` | take time from `/clock`, pass `true` in a simulator |
| `config_file` | settings file, `config/localization.yaml` of the package when empty |

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). Wheel positions, radius and signs come from
`rover_description`. A wheel reading is reported with a covariance that includes the speed noise along the wheel
and the steering noise across it, so `steer_noise_stddev` and `steer_variance_floor` change how much the filter
trusts the wheels.

## Limits

- When wheel data stops, `wheel_odom/body` stops and `/diagnostics` reports an error. The filter keeps
  predicting and its speed drifts, so the node that commands the wheels has to stop the rover.
- A wheel is lost after 0.1 s without data, so its source has to be faster than 10 Hz.
- `wheel_<name>/noise_mode` is a test input. Do not send it to a driving rover.
- The wheel chain reads the drive stack's `mobility/joint_states`, so a drive stack adapter has to run.

## Test

```bash
rover test rover_ekf
```

Suites: `src/tests/unit/autonomy/rover_ekf` (the maths modules) and `src/tests/ros2/autonomy/rover_ekf` (nodes, launch
files, processes, settings files, contract). The estimator check against ground truth is
`ros2 run rover_tests estimation_check.py [seconds]`.
