# rover_ukf

The same estimate as `rover_ekf`, with the unscented Kalman filter of `robot_localization` (`ukf_node`) in place
of the extended one. The sigma points follow the motion model through its nonlinearity, so no Jacobian is used.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base`: wheel velocities, the body velocity fit and the IMU covariances |
| `ukf_filter_node`, `navsat_transform_node` | the filter and the GPS conversion of `robot_localization` |

This package has no code of its own: the launch file wires the filter to the wheel chain and
`config/localization.yaml` holds the settings, built by `rover_localization_base.rl_settings`.

## Run

```bash
./rover build
./rover sim                                   # in one terminal
ros2 launch rover_ukf ukf.launch.py use_sim_time:=true   # in another
```

To run it next to `rover_ekf`, let one of them start the wheel chain and give each filter its own topic. Only one
filter may own `odom` to `base_footprint`:

```bash
ros2 launch rover_ekf ekf.launch.py
ros2 launch rover_ukf ukf.launch.py wheel_chain:=false publish_tf:=false odom_topic:=ukf/odometry/filtered
```

The settings are as in [`rover_ekf`](../rover_ekf/README.md), with three keys for the sigma points in the `ukf`
section:

| Key | Does | Default |
|---|---|---|
| `alpha` | spread of the sigma points around the mean, 1e-4 to 1. The 0.001 of robot_localization reached NaN within 10 s here, see below | 1.0 |
| `kappa` | secondary spread | 0.0 |
| `beta` | prior of the distribution, 2 is exact for a Gaussian | 2.0 |

A launch argument wins over the file, an empty one does not: `use_imu`, `use_gps`, `gps_topic`, `publish_tf`,
`wheel_chain`, `noisy_wheels`, `high_rate`, `use_sim_time`, `odom_topic` and `config_file`.

## Limits

- With `alpha` 0.001 the weight of the middle sigma point is about -1e6 (15 states), the rounding error of each
  step is magnified by it, and the estimate of a standing rover grew from 1e-15 to NaN in under 10 s. `alpha`
  0.5 reached NaN too, after longer. 1.0 ran 60 s without it.
- On a scripted 0.5 m/s drive (see the comparison in the commit that added the filters) the UKF with alpha 1.0
  reports about 0.42 m/s, 15 % low, where the EKF on the same data is within 1 cm. The same happens with one wheel
  and robot_localization's default noise, so it is not the settings of this package. The cause is not found.
  Treat the UKF here as not tuned.
- See [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain. GPS is tested only in the simulator, see [the comparison](../LOCALISATION.md#simulator-comparison).
- With the IMU and without GPS or wheel noise it gave NaN in both simulator worlds. The cause is not found.
