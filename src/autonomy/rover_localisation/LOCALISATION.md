# Localisation

Everything that estimates where the rover is. This folder is not a ROS package: it holds the localisation
packages and the package that tests them.

## What is here

| Folder | Holds |
|---|---|
| [`rover_localization_base`](rover_localization_base/README.md) | the wheel chain every filter uses, the GPS conversion launch, and the reader of `robot_localization` settings |
| [`rover_ekf`](rover_ekf/README.md) | extended Kalman filter of `robot_localization` |
| [`rover_ukf`](rover_ukf/README.md) | unscented Kalman filter of `robot_localization` |
| [`rover_aekf`](rover_aekf/README.md) | own EKF that adapts its noise with the Sage-Husa equations |
| [`rover_aekf_paper`](rover_aekf_paper/README.md) | own EKF with the adaptive laws of arXiv 1702.00884 |
| [`rover_histogram_filter`](rover_histogram_filter/README.md) | own grid (histogram) Bayes filter |
| [`localisation_testing`](localisation_testing/README.md) | simulator and performance comparison of the filters |

`rover_slam` is not here: it is the mapper, and stays in `src/autonomy`.

The filters depend on `rover_localization_base` and never on each other. `rover_aekf` and `rover_aekf_paper`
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
| Adaptive EKF, Sage-Husa | `ros2 launch rover_aekf aekf.launch.py` |
| Adaptive EKF, paper | `ros2 launch rover_aekf_paper aekf_paper.launch.py` |
| Histogram filter | `ros2 launch rover_histogram_filter histogram_filter.launch.py` |

All take `use_imu`, `use_gps`, `gps_topic`, `publish_tf`, `wheel_chain`, `noisy_wheels`, `high_rate`,
`use_sim_time`, `odom_topic` and `config_file`. Filter settings are in the package's `config/localization.yaml`,
wheel and IMU settings in `rover_localization_base/config/wheel_odometry.yaml`. To run a second filter next to a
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
`alpha` is 1.0, the `robot_localization` value 0.001 reached NaN here. **Not tuned**: it reads the speed about
15 % low in the comparison and the cause is not found.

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

## Simulator comparison

`./rover test --layer sim localisation_testing` (about 25 minutes) or
`ros2 run localisation_testing compare_in_sim.py --world marsyard --setup wheels_imu`.
Gazebo runs headless. All five filters get the same data during a 22 m drive within 3 m of the start: forward and
back, a circle each way, crab out and back, a turn on the spot. The truth is the simulator's `odom`. Each setup is
a test case in `sim/test_empty_world.py` and in `sim/test_marsyard.py`:

| Case | IMU | GPS | Noisy wheels |
|---|---|---|---|
| `test_wheels` | off | off | no |
| `test_wheels_imu` | on | off | no |
| `test_wheels_imu_gps` | on | on | no |
| `test_noisy_wheels` | off | off | yes |
| `test_noisy_wheels_imu` | on | off | yes |
| `test_noisy_wheels_imu_gps` | on | on | yes |

A case fails if a filter gives no estimate or a value that is not a number, if the drive did not happen, or if
the EKF's position rms is over its limit (about three times the first run, `scenarios.py`). Results go to
`test-results/localisation/`.

### First results: position rms in m, one run each

| World / setup | EKF | UKF | Sage-Husa | paper | histogram |
|---|---|---|---|---|---|
| empty / wheels | 0.57 | 0.91 | 0.91 | 0.78 | 0.44 |
| empty / wheels_imu | 0.16 | NaN | 0.55 | 0.48 | 0.21 |
| empty / wheels_imu_gps | 0.28 | 0.35 | 0.38 | 0.46 | 0.25 |
| empty / noisy_wheels | 0.89 | 0.95 | 0.64 | 0.77 | 0.56 |
| empty / noisy_wheels_imu | 0.78 | 0.77 | 0.21 | 0.66 | 0.26 |
| empty / noisy_wheels_imu_gps | 0.26 | 0.30 | 0.36 | 0.54 | 0.22 |
| marsyard / wheels | 0.57 | 2.28 | 0.93 | 0.75 | 0.46 |
| marsyard / wheels_imu | 0.16 | NaN | 0.55 | 0.49 | 0.21 |
| marsyard / wheels_imu_gps | 0.26 | 0.36 | 0.37 | 0.53 | 0.23 |
| marsyard / noisy_wheels | 0.84 | 2.03 | 0.84 | 0.46 | 0.44 |
| marsyard / noisy_wheels_imu | 0.75 | 0.80 | 0.15 | 0.46 | 0.33 |
| marsyard / noisy_wheels_imu_gps | 0.39 | 0.43 | 0.39 | 0.46 | 0.32 |

10 of 12 cases passed. Both `wheels_imu` cases fail because the UKF gives NaN; the cause is not found.
The table is the first run. A second run gave the same 10 of 12, with single values differing by up to about
1 m (UKF, marsyard / wheels: 2.28, then 1.30), so do not rank filters on small differences.
The drive stays in the clear middle of the marsyard, so it does not test rocks.

The GPS conversion needs an IMU whose heading is measured from east. The simulated IMU is set up so. It was
checked with one `wheels_imu_gps` run facing north (position rms 0.19 to 0.37 m, against about 2 m before that
setting); the 12 cases start facing east. A real IMU without a compass heading would need `navsat.yaw_offset` or
another heading source. Nothing here has run on the real rover.

## Quick comparison without a simulator

`ros2 run localisation_testing compare_filters.py clean|noisy|bias`: made up wheel readings, no physics, IMU and
GPS off, no turning. The truth is the integral of the commanded velocity.

### Results

Position error in metres, rms (final), over one 60 s, 29 m scripted drive per scenario on the wheel chain alone,
IMU and GPS off, heading not scored. One run each, so differences of a few centimetres mean nothing.

| Scenario | EKF | UKF | Sage-Husa | paper | histogram |
|---|---|---|---|---|---|
| clean | 0.06 (0.12) | 2.6 (4.3) | 0.29 (0.28) | 0.29 (0.28) | 0.39 (0.37) |
| noisy wheels | 3.4 (4.8) | 9.5 (16.1) | 3.5 (5.3) | 2.1 (2.8) | 6.4 (10.6) |
| wheel radius 5 % off | 0.81 (1.4) | 3.3 (5.5) | 1.0 (1.6) | 1.0 (1.6) | 1.1 (1.6) |

The adaptive filters lag when the rover starts moving, as their Q shrinks while it stands. No filter can see a
wheel radius that is wrong without GPS. Repeat with `ros2 run localisation_testing compare_filters.py <scenario>`.
