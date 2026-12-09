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
import ROS.

## Run

```bash
rover build
rover sim                                   # in one terminal
ros2 launch rover_ekf ekf.launch.py use_sim_time:=true   # in another
ros2 launch rover_ekf gps_fusion.launch.py                # GPS conversion alone, started by use_gps:=true
```

| Argument | Default | Does |
|---|---|---|
| `use_imu` | `false` | also fuse the IMU, the filter then runs in 3D |
| `use_gps` | `false` | also fuse GPS, starts `gps_fusion.launch.py` |
| `gps_topic` | `/gps/fix` | `NavSatFix` input |
| `publish_tf` | `true` | filter publishes `odom` to `base_footprint` |
| `noisy_wheels` | `false` | 0.5 m/s of noise on each wheel |
| `high_rate` | `false` | use every wheel sample, for feedback faster than 100 Hz (`config/high_rate.yaml`) |
| `use_sim_time` | `false` | take time from `/clock`, pass `true` in a simulator |

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). Wheel noise is in `config/steer_wheels.yaml`, the filter
in `config/ekf_rover_gazebo*.yaml`. Wheel positions, radius and signs come from `rover_description`.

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
