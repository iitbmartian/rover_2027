# rover_ekf

Estimates the rover's motion from its four steered wheels, the IMU and optionally GPS, with
`robot_localization`.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base`: wheel velocities, the body velocity fit and the IMU covariances |
| `ekf_filter_node`, `navsat_transform_node` | the filter and the GPS conversion of `robot_localization` |

This package has no code of its own: the launch files wire the filter to the wheel chain, and
`config/localization.yaml` holds the settings. The parameters are built by
`rover_localization_base.rl_settings`.

## Run

```bash
rover build
rover sim                                   # in one terminal
ros2 launch rover_ekf ekf.launch.py use_sim_time:=true   # in another
ros2 launch rover_ekf gps_fusion.launch.py                # GPS conversion alone, started by use_gps:=true
```

Every setting of the filter is in [`config/localization.yaml`](config/localization.yaml): the switches, the filter
(rate, frames, Q and P0), what each source fuses and the GPS conversion. The wheel chain, the IMU covariances and
the wheel noise are shared by all localization filters and are in
`rover_localization_base/config/wheel_odometry.yaml`. Each section has its comments in the file.

| Section | Sets |
|---|---|
| `switches` | `use_imu`, `use_gps`, `publish_tf`, `wheel_chain`, `high_rate`, `use_sim_time`, `gps_topic` |
| `ekf` | filter rate, timeout, frames, `process_noise_diagonal` (Q), `initial_estimate_diagonal` (P0), and any other `robot_localization` parameter |
| `sources` | the states each source fuses, its queue and `differential`, and `two_d_mode` with the IMU |
| `high_rate` | filter rate and queue size of `high_rate` |
| `navsat` | `navsat_transform_node`, with the IMU topic for the heading |

A launch argument wins over the file, an empty one does not. `config_file:=<path>` uses another copy of the file.

| Argument | Does |
|---|---|
| `use_imu` | also fuse the IMU, the filter then runs in 3D |
| `use_gps` | also fuse GPS, starts `gps_fusion.launch.py` |
| `gps_topic` | `NavSatFix` input |
| `publish_tf` | filter publishes `odom` to `base_footprint` |
| `wheel_chain` | start the wheel chain, false when another filter already runs it |
| `odom_topic` | topic of the estimate, `odometry/filtered` when empty |
| `noisy_wheels` | passed to the wheel chain, the noise of its `wheels.noise`, 0.5 m/s |
| `high_rate` | use every wheel sample, for feedback faster than 100 Hz |
| `use_sim_time` | take time from `/clock`, pass `true` in a simulator |
| `config_file` | settings file, `config/localization.yaml` of the package when empty |

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml), those of the wheel chain in the contract of
`rover_localization_base`.

## Limits

See [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain: lost wheel data, the
test noise input and the drive stack it needs. GPS is tested only in the simulator, see
[the comparison](../LOCALISATION.md#simulator-comparison).
