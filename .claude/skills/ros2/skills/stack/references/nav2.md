# Nav2

## Parts

| Server | Does | Action |
|---|---|---|
| `bt_navigator` | runs the behaviour tree for a goal | `navigate_to_pose`, `navigate_through_poses` |
| `planner_server` | global path on the global costmap | `compute_path_to_pose` |
| `smoother_server` | refines a path | `smooth_path` |
| `controller_server` | follows the path on the local costmap | `follow_path` |
| `behavior_server` | recoveries: spin, back up, wait, drive on heading | one per behaviour |
| `waypoint_follower` | a list of goals | `follow_waypoints` |
| `velocity_smoother` | limits acceleration of `cmd_vel` | topics |
| `collision_monitor` | stops or slows on raw sensor data | topics |
| `map_server`, `amcl` | static map and localization in it | topics |
| `lifecycle_manager` | configures and activates the others in order | services |

Planners, controllers, smoothers and behaviours are plugins. Their parameters live under the alias given in the
plugin list, such as `FollowPath.<name>`.

Nav2 needs the TF chain `map` to `odom` to `base_link` to the sensors, odometry on a topic, and a map or a costmap
built from sensors. SLAM or `amcl` provides `map` to `odom` ([slam-localization.md](slam-localization.md)).

## Lifecycle

`lifecycle_manager` takes `node_names` (ordered) and `autostart` (default `false`). It holds a bond with each
server: if one stops answering for `bond_timeout` seconds, the manager brings all of them down. A node that is
missing from `node_names` stays unconfigured.

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
```

## Velocity chain

Trace it before touching a robot. The Nav2 commands on this page are unverified against a running stack.

```bash
ros2 topic info -v /cmd_vel_nav
ros2 topic info -v /cmd_vel_smoothed
ros2 topic info -v /cmd_vel
```

In the stock bringup the chain is controller and behaviour servers to `cmd_vel_nav`, then `velocity_smoother` to
`cmd_vel_smoothed`, then `collision_monitor` to `cmd_vel`. A project launch file may remap any step.

In Jazzy, Nav2 publishes `geometry_msgs/msg/Twist` by default; `enable_stamped_cmd_vel: true` on every velocity
node switches to `TwistStamped`. Newer distributions default to stamped. Match the base's subscription type.

A goal sent to a real robot moves it. A person clears the area, holds the stop and sends or approves the goal. Set
velocity and acceleration limits in the controller, the behaviours and the smoother, and keep the base's own
command timeout.

## Costmaps

| | Global | Local |
|---|---|---|
| frame | `map` | `odom` |
| window | whole map, or rolling without a static map | rolling |
| usual layers | static, obstacle, inflation | voxel or obstacle, inflation |

- Shape: `footprint` (polygon) for a non-circular robot, `robot_radius` for a circular one. Feasible planners
  check the real footprint only when given one.
- Inflation: a wide, gentle field (`inflation_radius`, `cost_scaling_factor`) gives paths that keep to the middle.
- Obstacle sources list `observation_sources`, each with `topic`, `data_type`, marking, clearing and height limits.
- Zones: costmap filters (keep-out, speed) read a filter mask.

## Choosing plugins

| Base | Planner | Controller |
|---|---|---|
| circular differential or omni | NavFn, Smac 2D, Theta Star | DWB, MPPI, Regulated Pure Pursuit (differential) |
| non-circular differential or omni | Smac State Lattice | MPPI, DWB, RPP (differential) |
| Ackermann | Smac Hybrid-A* | MPPI, RPP |

- Rotation Shim rotates in place before following, for bases that can. Feasible planners make it unnecessary.
- Ackermann and other bases with a turning radius: set `minimum_turning_radius` in the planner and the
  controller's motion model to match. Choose a `FollowPath` setup that always drives arcs. Remove or replace the
  spin recovery in the behaviour tree and server.
- RPP follows a path closely and stops for obstacles; MPPI and DWB steer around them.

## Goals

```bash
ros2 action list -t
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0}, orientation: {w: 1.0}}}}" --feedback
```

Ctrl+C on `send_goal` asks to cancel. `nav2_simple_commander` gives a Python API for goals.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| goal rejected or action server absent | `ros2 lifecycle get`; manager log | fix the first server that failed to configure |
| servers stay inactive | `autostart`, `node_names` | add the node or start the manager |
| "Timed out waiting for transform" | `tf2_echo map base_link` | [frames-tf.md](frames-tf.md); `use_sim_time` |
| costmap empty | sensor topic, QoS, `frame_id`, obstacle height limits | match the source settings to the data |
| ghost obstacles remain | clearing settings, ranges | enable clearing; `raytrace_max_range` beyond `obstacle_max_range` |
| planner fails | goal or start in lethal or unknown space | clear the costmap, move the goal, check footprint and `allow_unknown` |
| path made, robot still | the velocity chain; `collision_monitor` state | fix the remap or type; check its sources and `source_timeout` |
| oscillation or progress failure | controller rate, limits, progress checker | lower speed, check odometry, tune the checker |
| parameter has no effect | plugin alias, node namespace, `ros2 param dump` | correct the key path |

Clear a costmap with its `clear_entirely_*_costmap` service. Read the controller and planner logs first: they name
the failing step.

## Sources

- [Navigation concepts](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/)
- [Configuration guide](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/),
  [tuning guide](https://docs.nav2.org/jazzy/configuration_and_development/tuning_guide/)
- [First-time robot setup](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/)

Distilled and rewritten for rover_2027 from the Nav2 documentation
([Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)), by the Nav2 project. Changed from the original.
Checked 2026-12-07 for Jazzy.
