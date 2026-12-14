# Troubleshooting

Start with `ros2 topic echo /mobility/state --once` and `ros2 topic echo /mobility/health --once`. Replace `ros2` with
`rover ros2` where the repository shortcut is set up.

| Symptom | Likely cause | Check |
|---|---|---|
| Nothing moves, `mobility/state` says `estop` or `braking` | the e-stop is on, or `safety/estop` was silent for 1.5 s | `ros2 topic echo /safety/estop`; release with `ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: false}"` |
| The release answers `success: false` | a request came less than 0.7 s before | wait 1 s and call again |
| Released, still no motion | the drive waits for a zero `cmd_vel` | send a zero command, or let the stick centre |
| `cmd_vel` is empty | `twist_mux` has no live source or the e-stop lock is on | `ros2 topic echo /cmd_vel_teleop`; `ros2 node list` shows `twist_mux` |
| `cmd_vel` arrives, setpoints do not move | wrong mode for the axes: crab ignores yaw, spot ignores x and y | `ros2 topic echo /mobility/steer_mode --once`; [steering-modes](steering-modes.md) |
| State `feedback_stale` | no wheel reports, or the adapter is not running | `ros2 topic hz /mobility/wheel_feedback`; check the adapter of the target |
| State `running`, one wheel does not turn | that wheel has stale feedback, named in `reason` | `ros2 topic echo /mobility/state`; `mobility/health/<wheel>` |
| State `setpoints_stale` or `braking_stale` | `swerve_kinematics` is down or slow | `ros2 node list`; `ros2 topic hz /mobility/wheel_setpoints` (100 Hz expected) |
| `mobility/health` says `commands_lost` | effort leaves `wheel_controller`, but no feedback returns | adapter of the target, its package documents the next step |
| `mobility/health` says `no_commands` | `wheel_controller` is down or leaves a wheel out | `ros2 topic echo /mobility/effort_cmd --once`: eight names expected |
| The steering mode request is refused | unknown name | `ros2 topic echo /mobility/steer_modes --once` lists the names |
| A front end shows no modes | it started before `swerve_kinematics` and QoS differs | the topic is latched: subscribe with transient local |
| Wheels oscillate | gains too high for the feedback rate | `loops.yaml` gains, `targets/real_drive.yaml` for the real rover |
| The wheel controller stops at start with `control_mode dynamic needs remote false` or names `dynamic.yaml` | `dynamic` with `remote: true`, or a negative or non-numeric value in the file | [dynamic-mode](dynamic-mode.md#switching-it-on) |
| `control_mode:=dynamic` is refused by the launch | `unity_control` is not `effort`, or `autotune:=true` is set | [startup-and-launch](startup-and-launch.md#refusals-at-launch) |
| Dynamic mode, no `mobility/slope` or `mobility/slip` | no IMU sample reaches `wheel_controller`: a best effort IMU publisher does not connect to a reliable subscription, or the IMU frame is not in the transform tree | `ros2 topic info /imu/data -v`; `ros2 run tf2_ros tf2_echo base_link <imu frame>` |
| `mobility/guard` alarm 1, 2 or 3 | the guard flagged an overload or a hot parked hold | `reason` in the message; [park-retreat-and-guard](park-retreat-and-guard.md) |
| The rover backs down a slope on its own | a park retreat after a hot parked hold | `ros2 topic echo /mobility/guard`; `park.retrace: false` turns it off |
| A wheel row of `mobility/health` warns with `sensor mismatch` | measured and modelled motor current disagree for 3 s | the board's current calibration, `guard.*.xcheck_*` |
| `autotune` ends at once with `ABORT` | e-stop, drive not `running`, stale feedback or no gain answer | the lines of `mobility/autotune/status`; [auto-tuner](auto-tuner.md#aborts) |
| `autotune` says `wheel_controller did not take the gains` | `gain_changes` is false: the node was not started by `autotune:=true` | start through `mobility.launch.py autotune:=true` |
| The steering oscillates on the real rover | the gains are unstable for the loop delay (about 100 ms) | [targets/README](../../configs/mobility/targets/README.md) |
| A node stops at start naming a parameter | a parameter file is missing from the launch | the message names the parameter and its file; [parameters](parameters.md) |
| Launch refuses a file | the file raises a limit of `limits.yaml` or holds a block for a renamed or removed node | lower the value; remove the block |
| `mobility/wheel_odom` stays empty | feedback lacks a steering angle or wheel speed for some wheel | `ros2 topic echo /mobility/wheel_feedback --once` |
| No transform `odom` to `base_footprint` | `publish_tf` is false, or `rover_ekf` owns it | `odometry.yaml`, `estimation` argument |
| `diagnostics` shows `mobility/cmd_vel` WARN | `cmd_vel` stopped while it asked for motion | the sender, `twist_mux` priorities |
