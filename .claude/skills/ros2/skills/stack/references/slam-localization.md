# SLAM and localization

All of these follow REP 105: odometry owns `odom` to `base_link`, SLAM or global localization owns `map` to `odom`
([frames-tf.md](frames-tf.md)).

## Choosing

| | slam_toolbox | RTAB-Map |
|---|---|---|
| input | 2D laser scan plus `odom` TF | RGB-D, stereo, 2D or 3D lidar, plus odometry |
| map | 2D occupancy grid and pose graph | 3D map, 2D grid, point cloud, OctoMap |
| loop closure | scan matching | visual appearance and proximity |
| saved as | serialized pose graph, or image map | one database file |
| suits | planar, structured, lidar | cameras, 3D structure, relocalizing by sight |

Pick one publisher of `map` to `odom` at a time.

## slam_toolbox

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
ros2 launch slam_toolbox online_sync_launch.py slam_params_file:=/path/slam.yaml
```

| Mode | Use |
|---|---|
| async | live robot: processes the newest scan and keeps up; `scan_queue_size: 1` |
| sync | keeps every scan, may lag; offline or small maps |
| `mode: localization` | localize in a serialized pose graph with a rolling scan buffer; accepts `/initialpose` |
| lifelong | continue and prune a saved graph; experimental |

| Parameter | Meaning |
|---|---|
| `odom_frame`, `map_frame`, `base_frame` | match the TF tree |
| `scan_topic` | absolute topic name, such as `/scan` |
| `mode` | `mapping` or `localization` |
| `map_file_name` | pose graph to load, without extension |
| `map_start_pose`, `map_start_at_dock` | where to resume |
| `resolution`, `max_laser_range`, `map_update_interval` | the published grid |
| `minimum_travel_distance`, `minimum_travel_heading` | movement before a scan is added |
| `transform_publish_period` | `0` stops the `map` to `odom` TF |
| `do_loop_closing`, `loop_search_maximum_distance` | loop closure |

Two ways to keep a map (service calls unverified):

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: /maps/lab}"
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: /maps/lab}}"
```

The serialized graph supports continued mapping and slam_toolbox localization. The saved image map suits
`map_server` and `amcl`. Localization mode needs good odometry and tuning; `amcl` on an image map is the simpler
start. Interactive mode and the RViz plugin allow manual correction on small maps.

## RTAB-Map

| Package or node | Role |
|---|---|
| `rtabmap_slam` / `rtabmap` | graph SLAM, publishes `map` to `odom` |
| `rtabmap_odom` / `rgbd_odometry`, `stereo_odometry`, `icp_odometry` | odometry from sensors |
| `rtabmap_sync` / `rgbd_sync`, `stereo_sync` | pack camera topics into one `RGBDImage` |
| `rtabmap_viz` | its own viewer |
| `rtabmap_launch` / `rtabmap.launch.py` | brings up the stack |

```bash
ros2 launch rtabmap_launch rtabmap.launch.py --show-args
```

**Odometry source.** Use `rtabmap_odom` when the robot has no other odometry. With wheel and IMU odometry, feed
that in, and either use it directly or pass its frame to visual or ICP odometry as `guess_frame_id`. Only one node
broadcasts the odometry transform (`publish_tf` on the others set false). A camera needs texture and light; a lidar
needs geometry; wheel odometry carries the robot where both fail.

**Inputs.** `frame_id` is the base frame. The `subscribe_*` parameters select inputs. `approx_sync: false` needs
identical stamps, and one nanosecond of difference publishes nothing. `approx_sync_max_interval` rejects stale
pairs. `qos` is `0` system default, `1` reliable, `2` best effort, and must match the publisher.

**Database.** `database_path` defaults to `~/.ros/rtabmap.db`. `delete_db_on_start`, or the `-d` argument, erases
it, so copy a map you want to keep first. A restart on an existing database continues it as a new session. It is
written on clean shutdown, so a killed node loses recent data. It also remembers the parameters it was built with.

**Modes.** `Mem/IncrementalMemory` `"true"` maps, `"false"` localizes. `set_mode_localization` and
`set_mode_mapping` switch at run time. RTAB-Map's own `Group/Name` parameters are passed as strings.

| Parameter | Meaning |
|---|---|
| `Rtabmap/DetectionRate` | map updates per second, default 1; `0` grows the map without bound |
| `RGBD/LinearUpdate`, `RGBD/AngularUpdate` | movement before a node is added |
| `Reg/Force3DoF` | planar motion (unverified) |
| `Grid/*` | how the 2D grid is built from sensor data |

Odometry covariance weights the graph links, so publish real values. An odometry reset starts a new map in the
database, merged again at the next loop closure.

## robot_localization

`ekf_node` and `ukf_node` fuse odometry, IMU, pose and twist inputs into `odometry/filtered` and one transform.

| Instance | `world_frame` | Publishes | Inputs |
|---|---|---|---|
| local | `odom` | `odom` to base | continuous: wheel velocity, IMU |
| global | `map` | `map` to `odom` | the same plus absolute fixes: GPS, pose |

Run the global one only when SLAM or `amcl` is not publishing `map` to `odom`. `publish_tf: false` turns the
transform off.

Each input has a 15-value `*_config` in the order x, y, z, roll, pitch, yaw, their velocities, then x, y, z
acceleration, read in the sensor's frame:

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom
    odom0: wheel/odometry
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  true,  false,
                   false, false, true,
                   false, false, false]
    imu0: imu/data
    imu0_config: [false, false, false,
                  false, false, true,
                  false, false, false,
                  false, false, true,
                  true,  false, false]
```

- Fuse velocities from wheel odometry, since its pose is the same data integrated.
- Fuse zero lateral velocity for a base that cannot slide sideways.
- With several absolute orientation sources, set `_differential` on all but one.
- Disable a variable in the config; inflating its covariance is the wrong tool. A fused variable needs a non-zero
  variance.
- IMU data follows ENU, with +9.81 on z when level, and a static transform to the base.
- `two_d_mode` suits flat ground. On rough terrain leave it off and fuse roll and pitch.

**GPS.** `navsat_transform_node` takes `gps/fix`, `imu` and filtered odometry and publishes `odometry/gps` for the
global filter, with `_differential: false`. The heading must read zero facing east: set `yaw_offset` and
`magnetic_declination_radians`.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| no map | input topic rate, QoS, `odom` to base TF | supply the missing input |
| scans dropped, "queue is full" | sensor frame in TF, clocks | publish the transform; match `use_sim_time` |
| RTAB-Map silent | stamps and `approx_sync`, `qos`, node warnings | match the sync policy and QoS |
| map smears on turns | yaw sign and rate, IMU mounting | fix odometry before tuning SLAM |
| robot jumps or oscillates | two publishers of one transform | keep one |
| filter output absent | no input received yet; `/diagnostics` | check topic names; `print_diagnostics` |
| GPS pose rotated | heading convention | set `yaw_offset` and declination |
| localization never matches | lighting, viewpoint, start pose | give an initial pose; remap the changed area |

## Sources

- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/README.md)
- [rtabmap_ros](https://github.com/introlab/rtabmap_ros/tree/ros2), including the
  [rtabmap_slam](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/README.md),
  [rtabmap_odom](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_odom/README.md) and
  [rtabmap_sync](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_sync/README.md) pages
- [robot_localization documentation](https://github.com/cra-ros-pkg/robot_localization/tree/jazzy-devel/doc)

Rewritten for rover_2027 in new wording from slam_toolbox (LGPL-2.1), by Steve Macenski; rtabmap_ros
(BSD-3-Clause), by IntRoLab; and robot_localization (BSD), by Tom Moore and Charles River Analytics. Changed from
the original. Checked 2026-12-07 for Jazzy.
