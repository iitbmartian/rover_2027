# The RTAB-Map pipeline

Why the settings of `config/rtabmap.yaml` are what they are, what was measured, and what to check when the map
looks wrong. Versions: ROS 2 Jazzy, Gazebo Harmonic, RTAB-Map 0.22.1 from apt.

## Pipeline

```
camera/image_raw, camera/depth_image, camera/camera_info -> rgbd_sync -> rgbd_image
rgbd_image (visual) or lidar/points (lidar), imu/data    -> odometry node -> rtabmap/odom, TF odom -> base_footprint
rgbd_image, lidar/points, imu/data, odometry             -> rtabmap -> map, cloud_map, mapData, TF map -> odom
```

`rgbd_sync` matches RGB, depth and intrinsics once, so odometry and mapper each subscribe to one topic. With
`ground_truth` or `ekf` no odometry node runs and the mapper reads the transform from TF.

The camera messages must be stamped with `camera_optical_frame` (z forward, x right, y down). With a body frame
there, the depth cloud lands on its side.

## Outputs

| Topic | What it is |
|---|---|
| `/map` | the 2D occupancy grid Nav2 plans on |
| `/cloud_map`, `/cloud_ground`, `/cloud_obstacles` | **occupancy cells as points, not raw scans** |
| `/mapData` | poses and each graph node's compressed raw scan |
| `/mapGraph`, `/mapPath`, `/info` | pose graph, trajectory, loop closure counters |
| `/rtabmap/odom` | estimated odometry, only with `visual` or `lidar` |

The cloud topics are assembled from grid cells. With `Grid/3D` false all cells sit at one height, so `/cloud_map`
is flat by construction (325 points spanning 8 cm on one run). RViz therefore shows an outline where
`rtabmap_viz` shows a scene: its 3D view assembles the raw scans of `/mapData` itself.

## Settings

### Why the grid is 2D, and the 3D cloud separate

Measured on an identical drive:

| | cloud points | z span | mapper iteration | resident memory |
|---|---|---|---|---|
| `Grid/3D` false | 325 | 0.08 m | 0.038 s | |
| `Grid/3D` true | 32726 | 1.05 m | 1.50 s | 1.3 GB |
| `dense_map:=true` | 7521 on `/dense_map/cloud_map` | 1.81 m | 0.18 s | 410 MB + 307 MB |

The detection rate is 1 Hz, so a 1.5 s iteration cannot keep up. `map_assembler` runs as its own process, so it
cannot stall the mapper.

### Why the grid stops at 8 m

16 lidar rings over +/-15 degrees at about 0.75 m height reach the ground only on seven circles:

| Ring | -15 | -13 | -11 | -9 | -7 | -5 | -3 deg |
|---|---|---|---|---|---|---|---|
| Ground radius | 2.80 | 3.25 | 3.86 | 4.74 | 6.11 | 8.57 | 14.31 m |

Ground and obstacle are told apart by height alone (`Grid/MaxGroundHeight`), so a ring turns into an obstacle
when the chassis pitches by `atan(0.15 / radius)`: 0.6 degrees at 14.31 m, 1.0 at 8.57, 1.4 at 6.11. Capping the
range at 8 m drops the two worst rings.

### Other choices

- Height thresholds instead of surface normals: the 0.15 m ground limit lets the rover plan over a 10 cm ledge
  it can climb.
- Both sensors: image features give the match, lidar geometry sharpens it (`Reg/Strategy` 2). It is set on the
  mapper only, `rgbd_odometry` does visual registration alone.
- No `subscribe_odom_info`: RTAB-Map has no sync of RGB-D, lidar and odometry info together, and only logs that
  it ignores the request.

## What was measured

In the Gazebo simulation, before the launch file and settings moved to this form. The node settings are the
same, but none of it has been repeated since.

- `lidar` on `bars.sdf`: odometry at 4.86 Hz against the 5 Hz lidar, the map grew from 1 to 31 nodes, 786 x 1207
  cells at 5 cm, no errors.
- `visual` on `marsyard.sdf`: initialised at once, 14.2 Hz, 0.06 m from ground truth after a 48 m circuit.
- Loop closure on `marsyard.sdf`: one global and two local space closures in two laps. A global closure
  (`loop_closure_id` on `/info`) is a visual one, proximity links use geometry alone.
- Localization: a 66 node map loaded whole and the database was left unchanged over 23 m of driving.
- Under `ground_truth`, `map` -> `odom` stayed within 5 mm and 0.2 degrees across loop closures. `lidar` stayed
  within about 0.1 m and 2 degrees of ground truth.

## When it misbehaves

| Symptom | Cause and check |
|---|---|
| `/map` never appears | `RGBD/CreateOccupancyGrid` must be `"true"` |
| nothing arrives, no errors | QoS: `qos` must be 1 (reliable) against the Gazebo bridge |
| the cloud is on its side | `camera/camera_info` must name `camera_optical_frame` |
| "Did not receive data" | stamps do not line up: `use_sim_time` the same everywhere, `/clock` published |
| odometry keeps resetting | crab, spot or explicit steering does not fit the motion model. Compare with `ground_truth` |
| `15 visual features required` for ever | the scene has no texture: use `lidar` or `ground_truth` |
| `no odometry is provided. Image 0 is ignored!` | nothing publishes `odom` -> `base_footprint` |
| the map tilts over a long run | check that `imu/data` arrives |
| localization finds an empty map | the database is written on a clean exit only: stop with Ctrl-C and let it finish |
| clock jumps back, thousands of `TF_OLD_DATA` | a Gazebo server or `rtabmap` of an earlier run is still alive |
