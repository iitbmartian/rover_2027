# Localisation

Everything that estimates where the rover is. This folder is not a ROS package: it holds the localisation
packages and the package that tests them.

## What is here

| Folder | Holds |
|---|---|
| [`rover_localization_base`](rover_localization_base/README.md) | the settings of the sensors, the wheel chain every filter uses, the GPS conversion and the readers of the settings |
| [`rover_ekf`](rover_ekf/README.md) | extended Kalman filter of `robot_localization` |
| [`rover_ukf`](rover_ukf/README.md) | unscented Kalman filter of `robot_localization` |
| [`rover_ukf_custom`](rover_ukf_custom/README.md) | own unscented Kalman filter, with checks on its covariance |
| [`rover_aekf`](rover_aekf/README.md) | own EKF that adapts its noise with the Sage-Husa equations |
| [`rover_aekf_paper`](rover_aekf_paper/README.md) | own EKF with the adaptive laws of arXiv 1702.00884 |
| [`rover_histogram_filter`](rover_histogram_filter/README.md) | own grid (histogram) Bayes filter |
| [`localisation_testing`](localisation_testing/README.md) | the test window, the simulator and performance comparison and its report |

`rover_slam` is not here: it is the mapper, and stays in `src/autonomy`.

The wheel chain and the four filters written here are C++ (Eigen, rclcpp components, built optimised), like
`robot_localization`; the launch files and the settings readers are Python. The filters depend on
`rover_localization_base` and never on each other. `rover_aekf` and `rover_aekf_paper`
each carry their own copy of the EKF core on purpose, so a fix in one core has to be considered for the other.

## Rules

1. A localisation package lives in this folder. Make it with `./rover new localisation <name>`.
2. Simulator and performance tests of localisation are in `localisation_testing/sim/`. Unit, node and launch
   tests are in `src/tests/autonomy/<package>`, like those of every package. `./rover check` enforces both.
3. A new method or comparison case is described in this file.

## Data flow

```
mobility/joint_states
  -> steer_wheel_splitter   -> wheel_<w>/steer_encoder (drive and steer of one wheel)
  -> steer_wheel_relay x4   -> wheel_<w>/odom_relayed  (that wheel's velocity in the body frame, with covariance)
  -> wheel_body_velocity    -> wheel_odom/body         (one body velocity fitted to the four wheels)
imu/data -> covariance_relay -> imu_relay              (IMU with the covariances the filters are given)

wheel_<w>/odom_relayed, wheel_odom/body, imu_relay (use_imu), odometry/gps (use_gps)
  -> one of the filters      -> odometry/filtered, tf odom -> base_footprint

gps/fix -> navsat_transform_node -> odometry/gps        (only with use_gps)
```

`<w>` is `fl`, `fr`, `rl`, `rr`.

## Running a filter

| Filter | Command |
|---|---|
| EKF | `ros2 launch rover_ekf ekf.launch.py` |
| UKF | `ros2 launch rover_ukf ukf.launch.py` |
| UKF, own | `ros2 launch rover_ukf_custom ukf_custom.launch.py` |
| Adaptive EKF, Sage-Husa | `ros2 launch rover_aekf aekf.launch.py` |
| Adaptive EKF, paper | `ros2 launch rover_aekf_paper aekf_paper.launch.py` |
| Histogram filter | `ros2 launch rover_histogram_filter histogram_filter.launch.py` |

All take `use_imu`, `use_gps`, `gps_topic`, `publish_tf`, `wheel_chain`, `noisy_wheels`, `high_rate`,
`use_sim_time`, `odom_topic`, `config_file` and `base_config_file`. Each setting is written in one file:

| File | Holds |
|---|---|
| [`localization_base.yaml`](rover_localization_base/config/localization_base.yaml) | switches, frames, what each sensor measures, all sensor noise, the wheel chain, the GPS conversion |
| `<filter package>/config/localization.yaml` | how that filter works: rate, Q, P0 and its own methods |

To run a second filter next to a
first one: `wheel_chain:=false publish_tf:=false odom_topic:=<name>`. Only one may publish the transform.

## The methods

### Wheel chain (`rover_localization_base`)

Each wheel measures a speed `s` and a steering angle `a`, giving the body velocity `s (cos a, sin a)`. Its
covariance is the first-order effect of the speed noise (along the wheel) and the steering noise (across it).
A least-squares fit over the four wheels at their positions gives the body yaw rate.

### EKF (`rover_ekf`)

`robot_localization`'s `ekf_node`, 15 states (pose, velocities, accelerations). It predicts with a motion model,
linearised by its Jacobian, and corrects with each sensor in turn. Noise (Q, and the covariances of the sensors)
is fixed. Without the IMU it runs flat (`two_d_mode`). Without GPS the position is dead reckoning.

### UKF (`rover_ukf`)

The same inputs and model with `ukf_node`: instead of linearising, it passes sigma points through the model.
`alpha` is 1.0, the `robot_localization` value 0.001 reached NaN here. The process noise of x, y, z, roll and
pitch is 0.001. It is usable in the simulator and **not robust** beyond it, see
[its limits](rover_ukf/README.md#limits).

### UKF, own (`rover_ukf_custom`)

An unscented filter written here, 12 states, fixed noise, each message's own variance. Only the prediction needs
sigma points, because every measurement reads states directly. The covariance is kept symmetric, a failed square
root is repaired and counted, and bad measurements are refused.

### Adaptive EKF, Sage-Husa (`rover_aekf`)

An EKF written here, 12 states. After each accepted measurement it re-estimates R of that sensor and Q from the
innovations, weighting recent ones more (forgetting factor). Both equations subtract a covariance and can go
negative, and R and Q cannot both be found from innovations, so there are bounds on both, a bound on the change
per step, a warm-up, outlier gating and resets.

### Adaptive EKF, paper (`rover_aekf_paper`)

The same filter with Eq. 11 and 15 of Akhlaghi, Zhou and Huang (arXiv 1702.00884): R from the residual after the
correction, Q from the innovation passed through the gain, both a blend with the old value (`alpha` 0.3). Nothing is
subtracted. Two floors the paper does not have (`q_min_ratio`, `r_min_ratio`) keep Q and R from collapsing.

### Histogram filter (`rover_histogram_filter`)

No Gaussian assumption on the pose: a probability for every cell of a grid over x, y and yaw, in a window that
follows the rover. The fused, smoothed wheel and IMU velocity shifts and blurs the grid (predict). A GPS position,
or optionally an absolute IMU yaw, multiplies it by a likelihood (correct). Without those the belief only spreads.
Resolution is limited by the cell (0.1 m, 10 degrees).

## The test window

```bash
ros2 launch localisation_testing localisation_testing.launch.py
```

Choose algorithms, sensor setups, worlds, quick tests, headless or with Gazebo's window, and repeats. It writes
`report.pdf`, `summary.csv` and `runs.csv`, see [localisation_testing](localisation_testing/README.md).

## Simulator comparison

`./rover test --layer sim localisation_testing` (about 25 minutes), the window, or
`ros2 run localisation_testing compare_in_sim.py --world marsyard --setup wheels_imu`.
All chosen filters get the same data. The truth is the simulator's `odom`. Each setup is a test case in
`sim/test_empty_world.py` and in `sim/test_marsyard.py`:

| Case | IMU | GPS | Noisy wheels |
|---|---|---|---|
| `test_wheels` | off | off | no |
| `test_wheels_imu` | on | off | no |
| `test_wheels_imu_gps` | on | on | no |
| `test_noisy_wheels` | off | off | yes |
| `test_noisy_wheels_imu` | on | off | yes |
| `test_noisy_wheels_imu_gps` | on | on | yes |

A case fails if a filter gives no estimate or a value that is not a number, if the drive did not happen, or if
the EKF's position rms is over its limit (`scenarios.py`).

### Results: position rms in m, mean ± spread of 3 runs

| World / setup | EKF | UKF | own UKF | Sage-Husa | paper | histogram |
|---|---|---|---|---|---|---|
| empty / wheels | 0.57 ±0.02 | 0.57 ±0.04 | 0.57 ±0.02 | 0.88 ±0.08 | 0.80 ±0.05 | 0.59 ±0.06 |
| empty / wheels_imu | 0.15 ±0.01 | 0.30 ±0.03 | 0.13 ±0.01 | 0.54 ±0.02 | 0.50 ±0.02 | 0.26 ±0.02 |
| empty / wheels_imu_gps | 0.33 ±0.06 | 0.24 ±0.03 | 0.40 ±0.16 | 0.42 ±0.05 | 0.53 ±0.08 | 0.26 ±0.04 |
| empty / noisy_wheels | 0.87 ±0.05 | 0.88 ±0.04 | 0.78 ±0.15 | 1.11 ±0.28 | 0.88 ±0.16 | 0.92 ±0.27 |
| empty / noisy_wheels_imu | 0.87 ±0.01 | 0.87 ±0.03 | 0.19 ±0.03 | 0.26 ±0.09 | 0.48 ±0.14 | 0.38 ±0.10 |
| empty / noisy_wheels_imu_gps (2 runs) | 0.44 ±0.06 | 0.42 ±0.04 | 0.58 ±0.06 | 0.23 ±0.02 | 0.44 ±0.04 | 0.26 ±0.05 |
| marsyard / wheels | 0.57 ±0.01 | 0.59 ±0.02 | 0.57 ±0.01 | 0.87 ±0.07 | 0.84 ±0.05 | 0.46 ±0.06 |
| marsyard / wheels_imu | 0.16 ±0.00 | 0.29 ±0.01 | 0.15 ±0.02 | 0.56 ±0.02 | 0.51 ±0.03 | 0.31 ±0.02 |
| marsyard / wheels_imu_gps | 0.38 ±0.14 | 0.26 ±0.03 | 0.31 ±0.11 | 0.37 ±0.05 | 0.48 ±0.15 | 0.26 ±0.01 |
| marsyard / noisy_wheels | 0.86 ±0.03 | 0.88 ±0.02 | 0.60 ±0.02 | 0.81 ±0.04 | 1.00 ±0.54 | 0.61 ±0.07 |
| marsyard / noisy_wheels_imu | 0.89 ±0.03 | 0.90 ±0.03 | 0.24 ±0.03 | 0.39 ±0.07 | 0.35 ±0.07 | 0.29 ±0.11 |
| marsyard / noisy_wheels_imu_gps | 0.32 ±0.01 | 0.47 ±0.12 | 0.44 ±0.07 | 0.33 ±0.06 | 0.46 ±0.07 | 0.28 ±0.05 |
| flat / wheels_imu (1 run) | 0.15 | 0.30 | 0.13 | 0.58 | 0.48 | 0.34 |
| ledge / wheels_imu (1 run) | 0.03 | 0.34 | 0.04 | 0.03 | 0.03 | 0.19 |
| bars / wheels_imu (1 run) | 1.20 | 1.05 | 1.21 | 1.99 | 1.96 | 1.24 |
| mean of the 35 runs of the first 12 rows | 0.54 | 0.56 | 0.41 | 0.57 | 0.61 | 0.41 |
| processor, % of one core | 16 | 16 | 74 | 80 | 79 | 69 |

No filter gave NaN in these runs. One of the 36 runs failed because Gazebo's controllers did not become active
within 180 s; the case was run again alone and passed. In C++ the filters written here cost about as much processor time as `robot_localization`
(own UKF and the two adaptive filters about 14 % of a core against 19 to 20 %, the histogram filter 38 %); the
Python versions took 70 to 90 %. Differences of 0.1 m between filters mean little where the spread is
that large. The loop drive stays in the clear middle of the marsyard, so it does not test rocks.

The GPS conversion needs an IMU whose heading is measured from east. The simulated IMU is set up so. It was
checked with one `wheels_imu_gps` run facing north (position rms 0.19 to 0.37 m, against about 2 m before that
setting); the cases start facing east. A real IMU without a compass heading would need `navsat.yaw_offset` or
another heading source. Nothing here has run on the real rover.

### In Unity

`ros2 launch localisation_testing localisation_testing_unity.launch.py` runs the same cases in the Unity scene
`mars_1`, see [localisation_testing](localisation_testing/README.md#in-unity) for what the scene has to publish.
Not run against Unity yet.

## Quick comparison without a simulator

`ros2 run localisation_testing compare_filters.py clean|noisy|bias`, or the window: made up wheel readings, no
physics, IMU and GPS off, no turning. The truth is the integral of the commanded velocity.

### Results

Position error in metres, rms (final), over one 60 s, 29 m scripted drive per scenario. One run each.

| Scenario | EKF | UKF | own UKF | Sage-Husa | paper | histogram |
|---|---|---|---|---|---|---|
| clean | 0.00 (0.00) | 2.5 (4.1) | 0.30 (0.63) | 0.29 (0.28) | 0.29 (0.28) | 0.39 (0.36) |
| noisy wheels | 1.8 (3.8) | NaN | 2.4 (5.1) | 1.4 (3.2) | 1.1 (1.0) | 1.5 (3.2) |
| wheel radius 5 % off | 0.80 (1.4) | 3.2 (5.3) | 1.1 (2.0) | 1.0 (1.6) | 1.0 (1.6) | 1.1 (1.7) |

The noise is random: in the noisy scenario one filter's error changes several fold from run to run. The adaptive
filters lag when the rover starts moving, as their Q shrinks while it stands. No filter can see a wheel radius
that is wrong without GPS. Why the library UKF falls short or fails here is in
[its limits](rover_ukf/README.md#limits).
