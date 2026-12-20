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
| `cmd_vel_topic` | `cmd_vel_nav` | where the collision monitor sends commands, an input of `twist_mux` |
| `limits_override` | empty | a target settings file whose lower limits cap the speeds |
| `namespace` | empty | not supported: anything but empty is refused |

Nav2 activates once `map` to `odom` to base frame is on TF. It needs `map` from SLAM. Goals must lie inside the
map built so far. `depth_cloud.yaml` is for `rtabmap_util/point_cloud_xyz`, which
`rover_bringup` starts as node `depth_cloud` with `depth/image`, `depth/camera_info` and `cloud` remapped to
`camera/depth_image`, `camera/camera_info` and `camera/depth_points`. Without it the local costmap has the
lidar only.

## Red zones

IRC 2027 (rulebook 3.0) makes every red area or object a no-go zone, 10% of the mission's points per entry. Both
costmaps of both files have a `red_zone_layer` on `red_zone/points`, from the `red_zone` node of
[rover_perception](../rover_perception/README.md). It is a layer of its own that only marks: a painted zone has no
height, so a lidar or depth raytrace would clear it, and a zone stays once it is out of view. Points of every
height count, ground included, since the detector sends red cells alone. The inflation layer comes after it, so
the planner keeps the footprint away. With `red_zone` not running the layer stays empty and changes nothing.
Start it with `ros2 launch rover_perception red_zone.launch.py` and calibrate it on clean soil.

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
- Nav2 does not set the steering mode. `pipeline.launch.py` calls `mobility/set_steer_mode` with `ackermann` when navigation starts; a Nav2 started alone expects `ackermann`.
- The rover can stall on the 8 cm bar of the `bars` world at crawl speed.

## Test

```bash
rover test rover_nav2
```

Suites: `src/tests/unit/autonomy/rover_nav2` (release zeros, settings) and `src/tests/ros2/autonomy/rover_nav2`
(`goal_cancel`, launch, parameters and contract). The sim file runs against Gazebo in `src/tests/sim/bringup/rover_bringup`.
