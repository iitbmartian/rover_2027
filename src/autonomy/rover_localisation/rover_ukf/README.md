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
| `alpha` | spread of the sigma points around the mean, 1e-4 to 1, see below | 1.0 |
| `kappa` | secondary spread | 0.0 |
| `beta` | prior of the distribution, 2 is exact for a Gaussian | 2.0 |

A launch argument wins over the file, an empty one does not: `use_imu`, `use_gps`, `gps_topic`, `publish_tf`,
`wheel_chain`, `noisy_wheels`, `high_rate`, `use_sim_time`, `odom_topic`, `config_file` and `base_config_file`.

## Tuning

Tried by replaying recorded simulator runs into many variants of the filter side by side.

| Value | Why |
|---|---|
| process noise of x, y, z, roll, pitch 0.001 | with 0.05 the IMU cases gave NaN, and in 2D the error changed between 0.5 and 3.8 m from run to run on the same data |
| process noise of yaw 0.05, not lower | from 0.02 down it gave NaN on the quick test's 29 m straight drive |
| `alpha` 1.0 | with robot_localization's 0.001 the weight of the middle sigma point is about -1e6 and a standing rover reached NaN within 10 s |

## Limits

- **Not robust.** On the straight drive the covariance stops being positive definite: its smallest eigenvalue goes
  to zero, a velocity variance turns negative and the state is NaN three samples later. `ukf_node` does not check
  this. The noise above avoids it on the data tried, it does not rule it out. `rover_ukf_custom` has the checks.
- **NaN on the noisy quick test**: 3 of about 13 runs. With the earlier values (0.05 for x, y, z, roll, pitch)
  none of 12 did, and with 0.05 for only x and y none of 6. Those values bring back the erratic error in 2D, and,
  for roll and pitch, the NaN with the IMU. No setting tried was free of both.
- **Falls short on long drives without GPS.** Nothing measures the heading, its variance grows to about 1 rad2 and
  the position advances too slowly: 2.8 m of error after 29 m, where the EKF has less than 0.01 m. The published
  velocity is right. The old note that this filter reads 15 % low was this. It fits the mean of the motion over an
  uncertain heading, and lowering the yaw noise to avoid it brings the NaN back.
- With the IMU and without GPS or wheel noise its error in the simulator is about two to three times the EKF's.
- See [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain. GPS is tested only in
  the simulator, see [the comparison](../LOCALISATION.md#simulator-comparison).
