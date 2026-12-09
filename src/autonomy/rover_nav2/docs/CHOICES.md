# Choices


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
