# rover_nav2

Nav2 settings, behavior trees and launch file: path planning, control and recovery on a SLAM map.

| File | Holds |
|---|---|
| `config/nav2_params_sim.yaml` | Gazebo: lidar and depth cloud, `base_footprint`, Ackermann |
| `config/nav2_params.yaml` | real rover, see [Real rover](#real-rover) |
| `config/depth_cloud.yaml` | the node that turns the depth image into `camera/depth_points` |
| `behavior_trees/*_ackermann.xml` | Jazzy's navigate to pose and through poses trees without Spin (sim) |
| `launch/navigation.launch.py` | the Nav2 servers, their lifecycle manager and `goal_cancel` |
| `rviz/nav2_sim.rviz` | map, costmaps, plans, footprint, lidar, goal tool |

## Run

```bash
rover build
ros2 launch rover_nav2 navigation.launch.py sim:=true     # Nav2 only, beside a simulator and SLAM
ros2 launch rover_nav2 navigation.launch.py               # loads nav2_params.yaml, see Real rover
```

| Argument | Default | Does |
|---|---|---|
| `sim` | `false` | `true` loads `nav2_params_sim.yaml`, else `nav2_params.yaml` |
| `use_sim_time` | `sim` | use `/clock`. Pass `true` or `false` if `sim` is `1` |
| `params_file` | by `sim` | another parameter file |
| `autostart` | `true` | activate the nodes at start |
| `cmd_vel_topic` | `cmd_vel_nav` | where the collision monitor sends commands, an input of `twist_mux` |
| `limits_override` | empty | a target settings file whose lower limits cap the speeds |
| `namespace` | empty | not supported: anything but empty is refused |

Nav2 activates once `map` to `odom` to base frame is on TF. It needs `map` from SLAM. Goals must lie inside the
map built so far. `depth_cloud.yaml` is for `rtabmap_util/point_cloud_xyz`. Start it as node `depth_cloud` with
`depth/image`, `depth/camera_info` and `cloud` remapped to `camera/depth_image`, `camera/camera_info` and
`camera/depth_points`, as the [steps below](#autonomy-in-gazebo) do. Without it the local costmap has the lidar only.

## Autonomy in Gazebo

Each command in its own terminal, in this order. Start the next one when the one before it is up. Run from the
repository root, so the relative file paths work.

```bash
ros2 launch rover_bringup sim.launch.py world:=empty_world.sdf
ros2 launch rover_teleop teleop.launch.py input:=none params:=configs/mobility/parameters/gazebo.yaml
ros2 launch rover_bringup mobility.launch.py parameters:=gazebo
ros2 launch rover_ekf ekf.launch.py use_imu:=true use_gps:=false noisy_wheels:=false publish_tf:=true use_sim_time:=true
ros2 launch rover_slam slam.launch.py odom_source:=ekf localization:=false delete_db_on_start:=true use_sim_time:=true
ros2 run rtabmap_util point_cloud_xyz --ros-args -r __node:=depth_cloud   --params-file src/autonomy/rover_nav2/config/depth_cloud.yaml -p use_sim_time:=true   -r depth/image:=/camera/depth_image -r depth/camera_info:=/camera/camera_info -r cloud:=/camera/depth_points
ros2 launch rover_nav2 navigation.launch.py sim:=true use_sim_time:=true cmd_vel_topic:=cmd_vel_nav limits_override:=configs/mobility/parameters/gazebo.yaml
ros2 service call mobility/set_steer_mode rover_msgs/srv/SetSteerMode "{mode: ackermann}"
```

| Step | Why |
|---|---|
| teleop with `input:=none` | the brake node. Without it the drive counts the brake as released |
| `mobility.launch.py` | the controls, with the wheel odometry that leaves `odom` to the filter |
| `ekf.launch.py` | owns `odom` to `base_footprint` |
| `slam.launch.py` | owns `map` to `odom` and publishes `map` |
| `depth_cloud` | the near-field cloud on `camera/depth_points` for the local costmap. Gazebo's own cloud is stamped with a frame whose axes it does not use |
| `navigation.launch.py` | starts after `map` and the transforms exist. `cmd_vel_nav` is an input of `twist_mux` |
| `set_steer_mode` | Nav2 asks for body motion. In an explicit steering mode the same command sweeps the wheels instead |

Start the filter, SLAM and the depth cloud about 8 s after the simulator, and navigation about 15 s after it, so that
Gazebo has loaded the world. [sim_stack.launch.py](../../tests/sim/bringup/rover_bringup/sim_stack.launch.py) starts the
same parts for the simulator tests, on those delays. The mapping erases the SLAM database at each start. Open RViz for the goals:
`rviz2 -d src/autonomy/rover_nav2/rviz/nav2_sim.rviz --ros-args -p use_sim_time:=true`. `ros2 run rover_tests autonomy_check.py`
drives to one goal.

## Interfaces

Topics and actions are in [`contract.yaml`](contract.yaml). Velocity leaves through a chain, all
`TwistStamped`: controller and behaviors publish `cmd_vel_raw`, the velocity smoother `cmd_vel_smoothed`, the
collision monitor `cmd_vel_nav`, which `twist_mux` of `rover_bringup` passes on as `cmd_vel`.

`odom_topic` is set separately for `bt_navigator`, `controller_server` and `velocity_smoother`. Change all three.

## Brake

`goal_cancel` cancels every navigation goal when `safety/brake` is on, and again at the release. Send a new
goal to carry on.

After a release the [drive waits for one zero command](../../controls/mobility/rover_drive_control/README.md#safety),
and Nav2 sends none before it starts a goal. So `goal_cancel` sends zero `TwistStamped` messages on `zero_topic`
(`cmd_vel_nav`, the autonomy input of `twist_mux`, set by the `cmd_vel_topic` launch argument) from `zero_delay`
(0.3 s) after each release, later than the drive's `release_settle` (0.2 s), which ignores an earlier zero. They repeat
at `zero_rate` (10 Hz) for `zero_duration` (1.0 s), so a teleop command that masks the first ones, for its 0.5 s mux
timeout, does not hold the gate shut. A new stop ends them, and repeated stop messages do not extend them. A goal sent
after that moves at once. The values are in `config/goal_cancel.yaml`.

## Choices

The launch file lists the nodes itself, because `nav2_bringup` depends on Gazebo, RViz and `slam_toolbox`. Localisation comes from SLAM, and docking and the filters are not launched. The reasons, and why the sim file differs from the real one (frames, Ackermann model, obstacle sources, inflation radii, timeouts): [docs/CHOICES.md](docs/CHOICES.md).

## Real rover

`nav2_params.yaml` differs from the sim file in assuming a differential
(skid steer) drive with NavFn and Spin, which the four wheel steer model is not. It lacks:

- a publisher of `obstacle_cloud`, its only obstacle source,
- a transform to `base_link` from state estimation, which publishes `base_footprint`,
- limits checked against the drive and the estimator (0.5 m/s, 1.0 rad/s).

## Known limits

- In simulation Nav2 reads the ground truth velocity on `odom`.
- The collision monitor uses the lidar only, which cannot see obstacles lower than about 0.5 m at 0.6 to 0.9 m.
- The acceleration limits are above what the drive delivers (about 0.8 m/s2).
- Nav2 does not set the steering mode. the last step of [autonomy in Gazebo](#autonomy-in-gazebo) calls `mobility/set_steer_mode` with `ackermann`; a Nav2 expects `ackermann` whoever starts it.
- The rover can stall on the 8 cm bar of the `bars` world at crawl speed.

## Test

```bash
rover test rover_nav2
```

Suites: `src/tests/unit/autonomy/rover_nav2` (release zeros, settings) and `src/tests/ros2/autonomy/rover_nav2`
(`goal_cancel`, launch, parameters and contract). The sim file runs against Gazebo in `src/tests/sim/bringup/rover_bringup`.
