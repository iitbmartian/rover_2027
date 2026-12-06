# rover_localization_base

The part every localization filter of the rover shares: the settings of the sensors, the wheel chain, the GPS
conversion and the builder of `robot_localization` parameters. A filter package (`rover_ekf`, `rover_ukf`, ...) depends on this and on no other filter.

| Node | Does |
|---|---|
| `steer_wheel_splitter` | `mobility/joint_states` to one drive and steer stream per wheel |
| `steer_wheel_relay` (as `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr`) | wheel velocity in the body frame, with its covariance and optional test noise |
| `wheel_body_velocity` | one body velocity fitted to the four wheels, for the yaw rate |
| `covariance_relay` | `imu/data` to `imu_relay` with the covariances the filters are given |
| `gps_relay` | only with `use_gps`: `gps/fix` to `gps_relay`, with a covariance when the source sends none |

Every node is C++ (`src/*_node.cpp`, rclcpp components, Eigen), like `robot_localization`'s. The logic is in
`wheel_split`, `wheel_velocity`, `body_fit`, `imu_covariance`, `gps_covariance`, `gps_origin`, `geometry`,
`angles`, `chi_square` and `parameter_guard` (`include/` and `src/`), which the filter packages link as
`rover_localization_base_core`. Only the `*_node.cpp` files include ROS messages. The Python part
(`base_settings.py`, `rl_settings.py`, `wheel_settings.py`, `rl_launch.py`) is what the launch files read, and
imports no ROS either. The package builds optimised (Release) unless the build says otherwise.

## Run

```bash
./rover build rover_localization_base
ros2 launch rover_localization_base wheel_odometry.launch.py use_sim_time:=true
```

## Settings

[`config/localization_base.yaml`](config/localization_base.yaml) is the one place for everything about the sensors
and everything the filters share. A filter's own `config/localization.yaml` holds only how that filter works, and a
key of this file written there is refused by name.

| Section | Sets |
|---|---|
| `switches` | `use_imu`, `use_gps`, `noisy_wheels`, `high_rate`, `use_sim_time`, `publish_tf`, `wheel_chain`, `gps_topic` |
| `frames` | the odom and base frame |
| `sensors` | per source its topic, the states it measures and its default variance, and flat mode with and without IMU |
| `imu` | the noise of the IMU and the variances the filters are told (floor + noise squared) |
| `gps` | the noise of the receiver, the variance floor, and the fixes averaged for the origin |
| `wheels` | the wheel relays, and the test noise of `noisy_wheels` (`wheels.noise`, 0.5 m/s) |
| `steer_wheel_splitter`, `wheel_body_velocity`, `high_rate` | the wheel chain |
| `navsat` | `navsat_transform_node` |

The noise under `imu` and `gps` is also that of the simulated sensors: `rover_bringup`'s `sim.launch.py` passes it
to the robot description.

A launch argument wins over the file, an empty one does not. Every launch file of the localisation packages, and
the simulator, takes `base_config_file:=<path>` for another copy of this file.

| Argument | Does |
|---|---|
| `noisy_wheels` | the test noise on each wheel |
| `high_rate` | use every wheel sample, for feedback faster than 100 Hz |
| `use_sim_time` | take time from `/clock`, pass `true` in a simulator |
| `base_config_file` | `config/localization_base.yaml` of the package when empty |

A wheel reading is reported with a covariance that includes the speed noise along the wheel and the steering
noise across it, so `steer_noise_stddev` and `steer_variance_floor` change how much a filter trusts the wheels.
Wheel positions, radius and signs come from `rover_description`.

## GPS

`gps_fusion.launch.py` starts `gps_relay` and `navsat_transform_node`, which gives `odometry/gps`. A filter's
launch file includes it with `use_gps:=true`. When several filters run side by side, start the conversion once:
give the others `gps_conversion:=false`. The heading comes from the IMU, so `navsat_transform_node` needs
`imu_relay` even with `use_imu:=false`.

**The rover has to stand still until the origin is set**, 5 s at 5 Hz. `navsat_transform_node` takes the origin
of `odometry/gps` from the first fix it gets, and the noise of that one fix would shift every position for the whole
run. So `gps_relay` holds back the first `gps.origin_fixes` fixes, passes on their mean as the first one, and logs
"origin set". Messages that say they have no fix do not count.

The simulated receiver is an RTK one, 2 cm horizontally. It publishes no covariance, so `gps_relay` gives each fix
`variance_floor + stddev^2`. A covariance sent by a real receiver is passed on unchanged. With a receiver of about
0.5 m, set `gps.horizontal_stddev` to that: such GPS does not improve on wheels and IMU over a drive of some tens
of metres, it only bounds the drift of long ones.

## For a filter package

- `base_settings.load_library_filter` (for `ekf_node` and `ukf_node`) and `load_own_filter` merge the filter's file
  with the base file. `rl_settings.filter_parameters(settings, on, section)` then builds the parameters of
  `ekf_node` or `ukf_node`. The 15 states are named (`vx`, `vyaw`, ...) and Q and P0 are given as their 15
  diagonal values. `source_options` in a filter's file adds what only that filter does with a source.
- Include `wheel_odometry.launch.py` for the wheel chain.

## Limits

- When wheel data stops, `wheel_odom/body` stops and `/diagnostics` reports an error. The filter keeps
  predicting and its speed drifts, so the node that commands the wheels has to stop the rover.
- A wheel is lost after 0.1 s without data, so its source has to be faster than 10 Hz.
- `wheel_<name>/noise_mode` is a test input. Do not send it to a driving rover.
- The chain reads the drive stack's `mobility/joint_states`, so a drive stack adapter has to run.
  Not run on the real rover.
