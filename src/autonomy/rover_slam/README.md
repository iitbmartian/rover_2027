# rover_slam

RTAB-Map mapping and localization from the RGB-D camera, the 3D lidar and the IMU.

## Run

Against the simulator, each in its own terminal:

```bash
rover sim
ros2 launch rover_slam slam.launch.py rviz:=true use_sim_time:=true
```

**Mapping erases the database at every start** (`delete_db_on_start:=true` is the default). Pass
`delete_db_on_start:=false` to extend a map, or `localization:=true` to use one without changing it.

| Argument | Default | Meaning |
|---|---|---|
| `odom_source` | `ground_truth` | `ground_truth`, `ekf`, `lidar` or `visual`, see below |
| `localization` | `false` | localise in an existing database instead of mapping |
| `database_path` | `~/.ros/rover_slam.db` | where the map is kept |
| `delete_db_on_start` | `true` | when mapping, erase the database at start |
| `viz` | `true` | `rtabmap_viz`: camera, cloud, pose graph, loop closures. `false` without a display |
| `rviz` | `false` | RViz with the map, clouds and TF |
| `dense_map` | `false` | a 3D cloud on `/dense_map/cloud_map` |
| `use_sim_time` | `false` | take time from `/clock`, pass `true` in a simulator. Untried on the rover |

## Odometry source

Exactly one node may publish `odom` -> `base_footprint`.

| `odom_source` | Published by | Works in |
|---|---|---|
| `ground_truth` | `gt_odom_tf` of `rover_gazebo`, the simulator's own pose. For debugging | every world |
| `ekf` | `rover_ekf`'s filter, started separately | |
| `lidar` | `icp_odometry`. Needs obstacles around | `bars`, `ledge`, `marsyard` |
| `visual` | `rgbd_odometry`. Needs a textured scene | `marsyard` |

The EKF publishes that transform by default. When it runs beside any source but `ekf`, start it with
`publish_tf:=false`.

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). The mapper publishes `map` -> `odom`. No node has a
namespace, so the grid is on `/map`, not `/rtabmap/map` as in RTAB-Map's own documentation.

## Settings

`config/rtabmap.yaml`, one block per node. The launch file reads it: it cannot be given to a node with
`--params-file`. [`docs/RTABMAP_PIPELINE.md`](docs/RTABMAP_PIPELINE.md) explains the main choices, what was
measured and what to check when the map looks wrong.

## Test

```bash
rover test rover_slam
```

Suites: `src/tests/unit/autonomy/rover_slam` (description) and `src/tests/ros2/autonomy/rover_slam` (launch file,
parameters). The steps that start SLAM beside the simulator and navigation are in [autonomy in Gazebo](../rover_nav2/README.md#autonomy-in-gazebo).
