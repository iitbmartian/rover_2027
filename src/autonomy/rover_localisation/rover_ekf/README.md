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

How the filter works is in [`config/localization.yaml`](config/localization.yaml). The switches, the frames, what
each source measures and the GPS conversion are in
[`rover_localization_base`](../rover_localization_base/README.md#settings), as for every filter.

| Section | Sets |
|---|---|
| `ekf` | filter rate, timeout, `process_noise_diagonal` (Q), `initial_estimate_diagonal` (P0), and any other `robot_localization` parameter |
| `source_options` | per source its queue, `differential` and any other `robot_localization` key |
| `high_rate` | filter rate and queue size of `high_rate` |

A launch argument wins over the files, an empty one does not. `config_file:=<path>` uses another copy of this
package's file, `base_config_file:=<path>` of the base file.

| Argument | Does |
|---|---|
| `use_imu` | also fuse the IMU, the filter then runs in 3D |
| `use_gps` | also fuse GPS, starts `gps_fusion.launch.py` |
| `gps_topic` | `NavSatFix` input |
| `publish_tf` | filter publishes `odom` to `base_footprint` |
| `wheel_chain` | start the wheel chain, false when another filter already runs it |
| `odom_topic` | topic of the estimate, `odometry/filtered` when empty |
| `noisy_wheels` | passed to the wheel chain, the noise of `wheels.noise` of the base file |
| `high_rate` | use every wheel sample, for feedback faster than 100 Hz |
| `use_sim_time` | take time from `/clock`, pass `true` in a simulator |
| `config_file` | this package's `config/localization.yaml` when empty |
| `base_config_file` | `localization_base.yaml` of `rover_localization_base` when empty |

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml), those of the wheel chain in the contract of
`rover_localization_base`.

## Limits

See [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain: lost wheel data, the
test noise input and the drive stack it needs. GPS is tested only in the simulator, see
[the comparison](../LOCALISATION.md#simulator-comparison).
