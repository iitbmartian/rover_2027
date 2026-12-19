# rover_histogram_filter

The rover's pose from its four steered wheels, as a grid (histogram) Bayes filter over `x`, `y` and `yaw`.
No histogram-filter package for ROS 2 exists and `filterpy` has only a 1D one, so it is written here in
C++ with Eigen. It depends on no other filter.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base`: wheel velocities, the body yaw rate fit |
| `histogram_filter_node` | the filter: `odometry/filtered`, `odom` to `base_footprint`, `/diagnostics`, optionally the belief as an `OccupancyGrid` |
| `navsat_transform_node` | GPS conversion of `robot_localization`, with `use_gps` |

C++ like `robot_localization`. Without ROS, in `include/rover_histogram_filter` and `src`: `grid` (the filter),
`velocity` (the input), `estimator` (time, counters) and the node `histogram_filter_node.cpp`.
`rover_histogram_filter/settings.py` turns the config file into node parameters for the launch file.
How the filter works is in [`config/localization.yaml`](config/localization.yaml), the sensors and switches are
in [`rover_localization_base`](../rover_localization_base/README.md#settings).
```bash
ros2 launch rover_histogram_filter histogram_filter.launch.py use_sim_time:=true
```

Launch arguments are the ones of the other filters: `use_imu`, `use_gps`, `gps_topic`, `publish_tf`,
`wheel_chain`, `noisy_wheels`, `high_rate`, `use_sim_time`, `odom_topic`, `config_file`, `base_config_file`.

## How it works

The belief `p(x, y, yaw)` is an array that sums to 1, over a window of the world that follows the rover.

- **predict** (`filter.rate`, 20 Hz). Velocity is not part of the state, it is the input: the wheels (`vx`,
  `vy`), the fitted body yaw rate and the IMU yaw rate are fused by inverse variance. Each yaw slice is
  moved by the rotated velocity times `dt`, the yaw axis by the yaw rate times `dt`, and the belief is blurred
  by the model noise plus the variance of the velocity measurement.
- **correct**. The belief is multiplied by the likelihood of the measurement and normalized (Bayes). Two exist:
  a GPS position (`use_gps`) and an absolute yaw (`source_options.imu.yaw_absolute`, off, the IMU has
  no magnetometer). A velocity has no likelihood over `x`, `y` or `yaw`, so it cannot correct anything.
- **output**: the mean position, the circular mean of the yaw, the covariance from the second moments of the
  grid. Roll and pitch come straight from the IMU, `z` is not estimated.

Without GPS nothing corrects the position, so the belief only spreads, like the position of the EKF
without GPS. `/diagnostics` says "dead reckoning" until the first correction.

## Details that matter

- A move smaller than a cell (1 cm per step against 10 cm cells) is collected and applied once it is a whole
  cell, as is the blur. Interpolating each step would blur the belief far more than the real noise. The
  mean is off by at most half a cell and the error does not grow.
- The velocity noise is taken as independent from step to step. A bias, such as a wheel radius that is wrong,
  is not modelled and shows as drift that the belief is sure of (a GPS fix pulls it back slowly).
- `velocity.variance_floor`: four wheels agree because their errors are shared, not because they are four
  independent sensors, so the fused variance is not allowed below it.
- Guards: a non-finite or lost belief starts again from a wide prior around the last mean (`resets`, a warning);
  a likelihood always keeps a small flat share (`likelihood_floor`) so an outlier fix cannot remove the belief;
  mass that leaves the window is counted (`mass_lost`); a gap longer than `velocity.max_dt` is not integrated.
- Cost per prediction is `(2 half_size / resolution)^2 * yaw_bins` cells: 80 x 80 x 36, about 1.5 ms. A
  finer grid costs quadratically.
- The yaw has `yaw_bins` bins (10 degrees). The belief of the start is at least one bin wide.

## Limits

- No map or lidar likelihood. `grid` and the estimator are laid out so one can be added as another
  `correct_*`, it is not done.
- Only the pose is estimated, the velocity published is the fused measurement.
- Not run on the real rover. GPS is tested only in the simulator. A GPS fix is applied to the belief at the time it arrives, not at
  its stamp.
