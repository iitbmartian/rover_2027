# rover_ukf_custom

The rover's estimate from its four steered wheels, the IMU and optionally GPS, with an unscented Kalman filter
written for this package. `rover_ukf` is the UKF of `robot_localization`, this one is ours.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base` |
| `ukf_custom_node` | the filter: measurements in, `odometry/filtered` and `odom` to `base_footprint` out, `/diagnostics` with its counters |
| `navsat_transform_node` | GPS conversion of `robot_localization`, with `use_gps` |

## Run

```bash
ros2 launch rover_ukf_custom ukf_custom.launch.py use_imu:=true use_sim_time:=true
```

How the filter works is in [`config/localization.yaml`](config/localization.yaml), the sensors and switches are in
[`rover_localization_base`](../rover_localization_base/README.md#settings). Launch arguments are those of the other
filters.

The filter is C++ with Eigen, like `robot_localization`: `include/rover_ukf_custom` and `src` hold `model`,
`ukf_core`, `estimator` and `measurements` without ROS, `ukf_custom_node.cpp` is the node.
`rover_ukf_custom/settings.py` turns the config file into node parameters for the launch file.

## How it works

States: `x y z roll pitch yaw vx vy vz vroll vpitch vyaw`, velocities in the body frame, constant over a step.

- **Prediction** by the scaled unscented transform: 2n+1 sigma points moved through the motion model. In
  `two_d_mode` only the six flat states get points.
- **Correction**: every measurement is a direct reading of some states, so the measurement model is linear, and
  there the unscented transform equals the Kalman equations. They are applied one sensor at a time (Joseph form).
- **Noise** is fixed: Q from the file, R from each message.
- **Guards**: P made symmetric after every step; with `alpha` 1 and `kappa` 0 no weight is negative; a failed
  square root is repaired and counted; measurements that are not finite, outliers and singular S are refused;
  a state or covariance that is not finite or too large is started again.

## Limits

- Nothing measures the heading. A UKF averages the motion over the heading uncertainty, so a large yaw process
  noise makes its position advance too slowly. Keep Q of yaw small (0.001 here).
- Only the pose, the velocities and their covariance are published. Not run on the real rover. GPS is tested only
  in the simulator.
