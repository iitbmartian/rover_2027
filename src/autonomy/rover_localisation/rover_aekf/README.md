# rover_aekf

The rover's estimate from its four steered wheels, the IMU and optionally GPS, with an extended Kalman filter
that adapts its own noise with the Sage-Husa equations. It is written for this package, not taken from
`robot_localization`, and carries its own copy of the filter core so that it depends on no other filter.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base`: wheel velocities, the body velocity fit and the IMU covariances |
| `aekf_node` | the filter: measurements in, `odometry/filtered` and `odom` to `base_footprint` out, `/diagnostics` with what it adapted |
| `navsat_transform_node` | GPS conversion of `robot_localization`, with `use_gps` |

The filter is C++ with Eigen, like `robot_localization`. The maths is in `include/rover_aekf` and `src` without
ROS: `model` (motion model), `ekf_core` (predict, update, guards), `sage_husa` (the adaptation), `estimator`
(sensors, time order, the adaptation applied) and `measurements` (what a message gives a sensor).
`aekf_node.cpp` is the node. `rover_aekf/settings.py` only turns the config file into node parameters for the
launch file. It builds optimised (Release) unless the build says otherwise.

## Run

```bash
./rover build
./rover sim                                    # in one terminal
ros2 launch rover_aekf aekf.launch.py use_sim_time:=true   # in another
```

How the filter works is in [`config/localization.yaml`](config/localization.yaml): rate, Q, P0, the gate and the
adaptation. The sensors, switches and frames are in
[`rover_localization_base`](../rover_localization_base/README.md#settings). A launch argument wins over the files,
an empty one does not: `use_imu`, `use_gps`, `gps_topic`, `publish_tf`, `wheel_chain`, `noisy_wheels`,
`high_rate`, `use_sim_time`, `odom_topic`, `config_file` and `base_config_file`.

## The filter

State, in the body frame for the velocities: `x y z  roll pitch yaw  vx vy vz  wroll wpitch wyaw`. The
velocities are constant over a step. In `two_d_mode` (no IMU) the height, roll, pitch and their rates stay zero.
Each measurement is a direct reading of some of these states: a wheel gives `vx vy vz`, the fitted body velocity
`wyaw`, the IMU `roll pitch` and the three rates, GPS `x y`. Measurements are applied one by one in the order
of their time stamps. One older than the state is dropped and counted.

## The adaptation (`sage_husa.cpp`)

With the innovation `e = z - h(x-)`, the gain `K`, and `d = (1 - b) / (1 - b^(k+1))` for the forgetting factor
`b` and `k` earlier adaptations:

```
R_k = (1 - d) R_{k-1} + d (e e' - H P- H')
Q_k = (1 - d) Q_{k-1} + d (K e e' K' + P+ - F P+_prev F')
```

Both subtract a covariance, so the raw value can be negative. The safeguards, all in the `adaptation` section:

| Safeguard | Does |
|---|---|
| diagonal only | only the variances are taken |
| `max_change_ratio` | each element moves at most this factor per adaptation |
| `r_ratio_bound`, `q_ratio_bound` | R and Q stay within this factor of where they started |
| `r_floor`, `q_floor` | smallest values, so both stay positive definite |
| `warmup_updates` | nothing changes during the first adaptations of each noise |
| `gate_probability` (filter) | a measurement beyond this chi-square probability is refused and nothing adapts to it |
| `max_dt` | a gap in the data freezes the adaptation of that update |
| not finite | a value that is not finite is refused, the noise stays as it was |
| `max_covariance_trace` (filter) | if P grows beyond it, P starts again from P0 and `/diagnostics` warns |

R is adapted per sensor, starting from the variance the first message of that sensor gives. Q is per second and
used as `Q * dt`. The adaptation runs after every accepted measurement, so with several sensors a step adapts
several times: `forgetting` is per measurement, not per step.

## Limits

- R and Q cannot both be found from the innovations. A Q that grows explains noise that R then no longer needs,
  and the pair drifts. Without `q_ratio_bound` the test case ran away to Q 3.2 and R 8e-6. Keep the bounds.
- Two sensors that disagree on the same state are not told apart from noise: the one that is off gets a larger R
  and less weight.
- The Euler rates are singular at a pitch of 90 degrees. They are held finite there, and a rover does not go there.
- Only the pose, the velocities and their covariance are published. See
  [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain and what it needs.
  Not run on the real rover. GPS is tested only in the simulator, see
  [the comparison](../LOCALISATION.md#simulator-comparison).
