# Topics and messages

Every topic and service at the mobility boundary. QoS is taken from the node code, `contract.yaml` files and the recorded graph in
`src/tests/ros2/system/mobility/expectations.yaml`. "reliable" is the queue of depth 10 unless a depth is named.
"latched" is reliable, transient local, depth 1 (`LATCHED` in `rover_node_kit/node/qos.py`): a late subscriber gets the last value.

## Topics

| Topic | Type | QoS | Rate | Publisher | Subscribers |
|---|---|---|---|---|---|
| `cmd_vel_teleop` | `geometry_msgs/TwistStamped` | reliable | by the sender; quiet when idle | `rover_teleop` | `twist_mux` |
| `cmd_vel_nav` | `geometry_msgs/TwistStamped` | reliable | by the sender | `rover_nav2` | `twist_mux` |
| `cmd_vel` | `geometry_msgs/TwistStamped` | reliable | follows the sources | `twist_mux` | `swerve_kinematics`, `mobility_health` |
| `mobility/steer_rate_cmd` | `std_msgs/Float64` | reliable | by the sender | `rover_teleop` | `swerve_kinematics` |
| `mobility/steer_mode` | `std_msgs/String` | latched | at start and each change | `swerve_kinematics` | `wheel_controller`, `rover_teleop` |
| `mobility/steer_modes` | `rover_msgs/SteerModes` | latched | once at start | `swerve_kinematics` | `rover_teleop` |
| `mobility/steer_aim` | `std_msgs/Float64` | reliable | 100 Hz, explicit mode only: nothing is published in the other modes | `swerve_kinematics` | `rover_teleop` |
| `mobility/wheel_setpoints` | `sensor_msgs/JointState` | reliable | 100 Hz | `swerve_kinematics`, or `autotune` during a tuning run | `wheel_controller`, `mobility_health`, the Unity adapter in setpoint mode |
| `mobility/effort_cmd` | `sensor_msgs/JointState` | reliable | 100 Hz | `wheel_controller` | the drive adapter, `mobility_health`, `autotune` |
| `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | reliable | set by the adapter | the drive adapter | `swerve_kinematics`, `wheel_controller` (twice with the dynamic guard, for the currents), `wheel_odometry`, `mobility_health`, `autotune` |
| `mobility/joint_states` | `sensor_msgs/JointState` | reliable | as `wheel_feedback` | the drive adapter | `model_joints`, `rover_ekf` |
| `mobility/suspension_states` | `sensor_msgs/JointState` | reliable | set by the Gazebo adapter | `gazebo_adapter` | `model_joints` |
| `mobility/state` | `rover_msgs/DriveState` | latched | 10 Hz and each change | `wheel_controller` | `mobility_health`, `autotune`, readers such as the operator window |
| `imu/data` | `sensor_msgs/Imu` | reliable, depth 50 | set by the IMU driver | the IMU of the target | `wheel_controller` with `control_mode: dynamic` |
| `mobility/guard` | `rover_msgs/DriveGuard` | reliable | `diagnostics_rate` (5 Hz), dynamic mode with the guard | `wheel_controller` | none in the stack |
| `mobility/slip` | `rover_msgs/DriveSlip` | reliable | 5 Hz, dynamic mode with the slip detector | `wheel_controller` | none in the stack |
| `mobility/slope` | `rover_msgs/SlopeEstimate` | reliable | 5 Hz, dynamic mode with the slope term | `wheel_controller` | none in the stack |
| `mobility/autotune/status` | `rover_msgs/AutotuneStatus` | reliable | one per line of a tuning run | `autotune` | operator |
| `mobility/diagnostics` | `diagnostic_msgs/DiagnosticArray` | reliable | `swerve_kinematics` 2 Hz, `wheel_controller` 5 Hz | both | `mobility_health` (the guard values of `wheel_controller`) |
| `mobility/health` | `diagnostic_msgs/DiagnosticArray` | reliable | 2 Hz | `mobility_health` | none in the stack |
| `mobility/wheel_odom` | `nav_msgs/Odometry` | reliable | one per feedback message | `wheel_odometry` | none in the stack |
| `joint_states` | `sensor_msgs/JointState` | reliable | one per drive joint message | `model_joints` | `robot_state_publisher` |
| `tf` | `tf2_msgs/TFMessage` | reliable | one per feedback message | `wheel_odometry` (with `publish_tf`) | all |
| `safety/estop` | `std_msgs/Bool` | latched | 2 Hz and each change | `estop` | `twist_mux`, `swerve_kinematics`, `wheel_controller`, `mobility_health`, the adapter, `rover_teleop`, `rover_nav2` |
| `mobility/controller_config` | `std_msgs/String` | latched | start, then every 1.0 s | `wheel_controller`, `remote: true` only | Unity |
| `mobility/controller_enable` | `std_msgs/Bool` | reliable | 100 Hz, `remote: true` only | `wheel_controller` | Unity |

Notes:

- `twist_mux` subscribes with best effort and reliable publishers connect to it. Followers of `safety/estop` open both a
  live and a latched subscription (`EstopFollower`, `StateSubscription`), so a publisher of either kind is heard.
- `mobility/wheel_feedback` and `mobility/joint_states` carry the same positions and velocities. A drive node reads one of
  them, chosen by `feedback_msg` (`wheel_feedback` by default).
- `mobility/wheel_odom` has no subscriber in the checked contracts. `rover_ekf` publishes its own `wheel_odom/body` from `mobility/joint_states`.
- `imu/data` is read with a reliable subscription of depth 50, so the IMU publisher of a target must be reliable too. `mobility/guard`, `mobility/slip` and `mobility/slope` exist only with `control_mode: dynamic`.
- Names are relative and listed in `configs/mobility/names.yaml`; launch files remap them.

## Services

| Service | Type | Server | Clients |
|---|---|---|---|
| `mobility/set_steer_mode` | `rover_msgs/srv/SetSteerMode` | `swerve_kinematics` | `rover_teleop`, any tool |
| `safety/estop_request` | `std_srvs/srv/SetBool` | `estop` | `rover_teleop`, any tool |

## Messages

| Message | Fields that matter | Defined in |
|---|---|---|
| `JointState` of `mobility/wheel_setpoints` | `name`: eight joints, steering then drive. `position`: steering angle (rad), NaN for drive. `velocity`: steering rate (rad/s), drive wheel speed (rad/s) | `sensor_msgs` |
| `JointState` of `mobility/effort_cmd` | `name`: eight joints. `effort`: -1 to 1, a duty fraction | `sensor_msgs` |
| `rover_msgs/WheelFeedback` | `modules[]` one per wheel with data: `wheel`, `steer_position` (rad), `steer_velocity` (rad/s), `drive_velocity` (rad/s), `steer_current`, `drive_current` (A, NaN without a sensor), `flags` (`STEER_VALID`, `DRIVE_VALID`, ...), `source` | `rover_msgs/msg/WheelFeedback.msg`, `WheelModuleState.msg` |
| `rover_msgs/DriveState` | `state` (`INIT`, `RUNNING`, `ESTOP`, `BRAKING`, `BRAKING_STALE`, `FEEDBACK_STALE`, `SETPOINTS_STALE`), `estop`, `steer_mode`, `reason` | `rover_msgs/msg/DriveState.msg` |
| `rover_msgs/DriveGuard` | `alarm` (`NONE` 0, `ALARM` 1, `RETRACE` 2, `HOLD` 3), `reason`, `cannot_progress[]`, `hot_holds[]` | `DriveGuard.msg` |
| `rover_msgs/DriveSlip` | `any`, `vehicle`, `stuck`, `reference_vx`, `reference_vy` (m/s), `wheels[]` of `WheelSlip`: `wheel`, `slipping`, `slip_ratio`, `residual` (m/s), `ground_speed` (m/s) | `DriveSlip.msg`, `WheelSlip.msg` |
| `rover_msgs/SlopeEstimate` | `ready`, `trust` (0 to 1), `pitch`, `roll` (rad, REP 103), `k_slope` (duty per unit sin), `cg_height` (m), `learned`, `max_duty` | `SlopeEstimate.msg` |
| `rover_msgs/AutotuneStatus` | `phase` (`WAIT` 0 to `ABORTED` 7), `joint`, `warning`, `text` | `AutotuneStatus.msg` |
| `rover_msgs/SteerModes` | `modes[]` of `SteerModeRoles`: `name` and the role of `linear_x`, `linear_y`, `angular_z` (`speed`, `yaw`, `spin`, `aim`, `none`) | `SteerModes.msg`, `SteerModeRoles.msg` |
| `rover_msgs/srv/SetSteerMode` | request `mode`; reply `success`, `message` | `rover_msgs/srv/SetSteerMode.srv` |

A reader of `WheelFeedback` keeps only finite values within `RoverValues.plausible_limits()` and only for modules flagged valid
(`rover_drive_joints/messages/wheel_feedback_msg.py`). A joint missing from a message is missing, never NaN.

`rover_msgs` is append only. A breaking change takes a new message name.
