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
ros2 launch rover_bringup pipeline.launch.py              # simulator, estimation, SLAM and Nav2
```

| Argument | Default | Does |
|---|---|---|
| `sim` | `false` | `true` loads `nav2_params_sim.yaml`, else `nav2_params.yaml` |
| `use_sim_time` | `sim` | use `/clock`. Pass `true` or `false` if `sim` is `1` |
| `params_file` | by `sim` | another parameter file |
| `autostart` | `true` | activate the nodes at start |
| `namespace` | empty | not supported: anything but empty is refused |

Nav2 activates once `map` to `odom` to base frame is on TF. It needs `map` from SLAM. Goals must lie inside the
map built so far. `depth_cloud.yaml` is for `rtabmap_util/point_cloud_xyz`, which
`rover_bringup` starts as node `depth_cloud` with `depth/image`, `depth/camera_info` and `cloud` remapped to
`camera/depth_image`, `camera/camera_info` and `camera/depth_points`. Without it the local costmap has the
lidar only.

## Interfaces

Topics and actions are in [`contract.yaml`](contract.yaml). Velocity leaves through a chain, all
`TwistStamped`: controller and behaviors publish `cmd_vel_raw`, the velocity smoother `cmd_vel_smoothed`, the
collision monitor `cmd_vel_nav`, which `twist_mux` of `rover_bringup` passes on as `cmd_vel`.

`odom_topic` is set separately for `bt_navigator`, `controller_server` and `velocity_smoother`. Change all three.

## E-stop

`goal_cancel` cancels every navigation goal when `safety/estop` is on, and again at the release. Send a new
goal to carry on.

After a release the [drive waits for one zero command](../../controls/mobility/rover_drive_control/README.md#safety),
and Nav2 sends none before it starts a goal. So `goal_cancel` sends zero `TwistStamped` messages on `zero_topic`
(`cmd_vel_nav`, the autonomy input of `twist_mux`, set by the `cmd_vel_topic` launch argument) from `zero_delay`
(0.3 s) after each release, later than the drive's `release_settle` (0.2 s), which ignores an earlier zero. They repeat
at `zero_rate` (10 Hz) for `zero_duration` (1.0 s), so a teleop command that masks the first ones, for its 0.5 s mux
timeout, does not hold the gate shut. A new stop ends them, and repeated stop messages do not extend them. A goal sent
after that moves at once. The values are in `config/goal_cancel.yaml`.

## Choices

- The launch file lists the nodes itself: `nav2_bringup` depends on Gazebo, RViz and `slam_toolbox`.
- Collision monitor: a source silent for longer than `source_timeout` (1 s) zeroes `cmd_vel_nav`. A rover that
  plans but does not move usually has a missing obstacle cloud.
- Docking is not launched, nothing docks and `opennav_docking` 1.3.x can segfault while configuring, which
  leaves every Nav2 node inactive. Its parameters are kept.
- Keepout and speed filters are configured but disabled, and no filter mask server is launched.
- Localisation comes from SLAM. `amcl`, `map_server` and `map_saver` have parameters but are not launched.

Why the sim file differs:

- Frames: `base_footprint` is on the ground, `base_link` 0.72 m above it, and obstacle heights are measured in
  the base frame.
- Ackermann: the drive turns on a radius of 0.8 m or more and cannot turn in place. So the controller uses the
  Ackermann model, the planner is Smac hybrid A*, and the trees leave out Spin.
- Obstacles: `lidar/points` and `camera/depth_points`, 0.15 to 1.0 m above the ground. The simulator's
  `camera/points` is stamped with the wrong frame, do not use it.
- Inflation radii (0.85 m local, 1.0 m global) exceed the footprint's circumscribed radius (0.78 m).
- The collision check covers the whole footprint, a centre point check lets corners clip walls.
- `wait_for_service_timeout` and `default_server_timeout` are raised, at the defaults a busy planner can abort
  the bringup or a goal.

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
- Nav2 does not set `mobility/steer_mode`. It expects `ackermann`.
- The rover can stall on the 8 cm bar of the `bars` world at crawl speed.
