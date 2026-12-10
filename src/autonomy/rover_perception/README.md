# rover_perception

Camera perception. It holds the red zone detector. Object detection and AR tags are planned.

## Red zones

IRC 2027 (rulebook section 3.0): any area or object marked red is a contaminated no-go zone, such as a red rock or a
red traffic cone. Each entry costs 10% of that mission's points, and the rule holds in every field mission, driven
by hand or autonomously.

The `red_zone` node learns what today's soil looks like and flags ground patches that are unlike it **and** redder
than it, so no fixed red threshold needs tuning on site. The method comes from the `redzone_cv` kit:

1. **Calibrate** (the Recon pass). Patches of clean soil are fitted with a Gaussian mixture over Lab a\*, b\*,
   chroma, HSV saturation and texture. The anomaly threshold is the 99th percentile of soil scores. The worst 2%
   are trimmed and the model refitted once, so a stray red object is not learned as soil.
2. **Detect**, two paths. Mean path: the patch is anomalous, its a\* is `z_a` robust SDs above the soil, and its hue
   is redder. Pixel path: at least `red_frac_min` of its pixels are each red, which catches small or far objects.
3. **Filter.** Isolated cells are dropped unless strongly red. A per-cell moving average must reach `confirm`.
4. **Learn.** Every `update_every_s`, unflagged cells of the strip ahead of the wheels join a rolling soil buffer,
   and the model is refitted. Recon samples keep at least 30% of the share, and nothing redder than `guard_z_a`
   is ever learned.

| Module (`rover_perception/red_zone/`) | Holds |
|---|---|
| `detector_settings.py` | the frozen settings, filled from YAML |
| `soil_features.py`, `soil_model.py`, `soil_memory.py` | features, the soil model, the calibration and rolling samples |
| `red_zone_detector.py` | detection, filtering, self-supervised update |
| `zone_points.py` | confirmed cells to 3D points through the registered depth |
| `zone_overlay.py` | the operator's annotated image |
| `calibration_pass.py`, `camera_frames.py` | frame collection for a calibration, message conversion |
| `red_zone_node.py` | the thin node |

## Run

```bash
rover build rover_perception
ros2 launch rover_perception red_zone.launch.py                      # use_sim_time:=true in Gazebo
ros2 service call /red_zone/calibrate std_srvs/srv/Trigger           # camera on clean soil, e.g. in Recon
rover test rover_perception
```

The node publishes nothing until it is calibrated. Set `calibration.at_start: true` to calibrate on the first
frames instead.

## Interfaces

Listed in `contract.yaml`; names in `config/names.yaml`.

| Name | Type | |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/Image` | in, colour |
| `camera/depth_image` | `sensor_msgs/Image` | in, depth registered to the colour image, 32FC1 m or 16UC1 mm |
| `camera/camera_info` | `sensor_msgs/CameraInfo` | in, intrinsics of the colour image |
| `red_zone/points` | `sensor_msgs/PointCloud2` | out, confirmed red cells in the camera optical frame, empty when none |
| `red_zone/overlay` | `sensor_msgs/Image` | out, bgr8, confirmed cells red, unconfirmed outlined, only with a subscriber |
| `red_zone/calibrate` | `std_srvs/Trigger` | fit the soil model on the next `calibration.frames` frames |

## Parameters

Every value is in `config/red_zone.yaml`, with its unit and reason. A missing one stops the node by name.

| Name | Meaning |
|---|---|
| `process_rate` | Hz, frames detected per second |
| `detector.*` | the detector values of the `redzone_cv` kit (`config_default.json`) plus its fixed constants |
| `calibration.*` | frames of a pass, the region (`roi` or `strip`), and whether to calibrate at start |
| `points.*` | samples per cell, depth range, largest colour to depth stamp gap |
| `qos.*` | delivery settings of each topic |

## Not wired yet

This package only adds the detector. No other package reads its output yet, so nothing else changes. To make
Nav2 avoid red zones, add `red_zone/points` as an observation source of the obstacle layer of the costmaps in
`rover_nav2`. Flat painted zones sit at ground height, so that source needs `min_obstacle_height` below the ground,
and `clearing: false` so a zone is not cleared once out of view. The `rover_nav2` owners decide this.

## Limits

- The values are tuned on handheld videos. Retune on rover footage with `redzone_cv/evaluate.py`.
- The strip is the bottom of the image, not the ground the rover has driven over. Pose and depth would do better.
- A refit takes about 20 ms every 2 s, in the processing callback.
