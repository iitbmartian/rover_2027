# rover_localization_base

The part every localization filter of the rover shares: the wheel chain, and the builder of `robot_localization`
parameters. A filter package (`rover_ekf`, `rover_ukf`, ...) depends on this and on no other filter.

| Node | Does |
|---|---|
| `steer_wheel_splitter` | `mobility/joint_states` to one drive and steer stream per wheel |
| `steer_wheel_relay` (as `wheel_fl`, `wheel_fr`, `wheel_rl`, `wheel_rr`) | wheel velocity in the body frame, with its covariance and optional test noise |
| `wheel_body_velocity` | one body velocity fitted to the four wheels, for the yaw rate |
| `covariance_relay` | `imu/data` to `imu_relay` with the covariances the filters are given |
| `gps_relay` | only with `use_gps`: `gps/fix` to `gps_relay`, with a covariance when the source sends none |

The maths is in `wheel_split.py`, `wheel_velocity.py`, `body_fit.py` and `imu_covariance.py`, none of which
import ROS. `rl_settings.py` and `wheel_settings.py` read the settings files for the launch files, also without ROS.

## Run

```bash
./rover build rover_localization_base
ros2 launch rover_localization_base wheel_odometry.launch.py use_sim_time:=true
```

Every setting is in [`config/wheel_odometry.yaml`](config/wheel_odometry.yaml). A launch argument wins over the
file, an empty one does not. `config_file:=<path>` uses another copy.

| Argument | Does |
|---|---|
| `noisy_wheels` | the `wheels.noise` on each wheel, 0.5 m/s |
| `high_rate` | use every wheel sample, for feedback faster than 100 Hz |
| `use_sim_time` | take time from `/clock`, pass `true` in a simulator |
| `config_file` | settings file, `config/wheel_odometry.yaml` of the package when empty |

A wheel reading is reported with a covariance that includes the speed noise along the wheel and the steering
noise across it, so `steer_noise_stddev` and `steer_variance_floor` change how much a filter trusts the wheels.
Wheel positions, radius and signs come from `rover_description`.

## GPS

`gps_fusion.launch.py` starts `gps_relay` and `navsat_transform_node`, which gives `odometry/gps`. A filter's
launch file includes it with `use_gps:=true`. The simulator publishes `/gps/fix` (about 0.5 m noise) without a
covariance, so `gps_relay.horizontal_variance` and `vertical_variance` of `config/wheel_odometry.yaml` are used.
When several filters run side by side, start the conversion once: give the others `gps_conversion:=false`.
The heading comes from the IMU, so `navsat_transform_node` needs `imu_relay` even with `use_imu:=false`.

## For a filter package

- `rl_settings.filter_parameters(settings, on, section)` builds the parameters of `ekf_node` or `ukf_node` from a
  file with `switches`, `sources`, `high_rate`, `navsat` and the filter's own section. The 15 states are named
  (`vx`, `vyaw`, ...) and Q and P0 are given as their 15 diagonal values.
- Include `wheel_odometry.launch.py` for the wheel chain.

## Limits

- When wheel data stops, `wheel_odom/body` stops and `/diagnostics` reports an error. The filter keeps
  predicting and its speed drifts, so the node that commands the wheels has to stop the rover.
- A wheel is lost after 0.1 s without data, so its source has to be faster than 10 Hz.
- `wheel_<name>/noise_mode` is a test input. Do not send it to a driving rover.
- The chain reads the drive stack's `mobility/joint_states`, so a drive stack adapter has to run.
  Not run on the real rover.
