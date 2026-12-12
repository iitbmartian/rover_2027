# Data flow

![cmd_vel from twist_mux through swerve_kinematics and wheel_controller to the drive adapter, and the readers of the feedback](diagrams/data-flow.svg)

*From a command source to the adapter. The chart stops at the topics that leave mobility.*

## Steps

| Step | Node | Reads | Writes |
|---|---|---|---|
| 1 | `rover_teleop`, `rover_nav2` | operator input, goals | `cmd_vel_teleop`, `cmd_vel_nav` (`TwistStamped`) |
| 2 | `twist_mux` | both inputs, `safety/estop` | `cmd_vel`: the highest priority input that is still talking (teleop 100, navigation 10, each silent after 0.5 s); nothing while `safety/estop` is true |
| 3 | `swerve_kinematics` | `cmd_vel`, `mobility/steer_rate_cmd`, `safety/estop` | `mobility/wheel_setpoints`: steering angle (rad) and rate (rad/s), wheel speed (rad/s) |
| 3a | `autotune` (with `autotune:=true`, in place of step 3) | feedback, effort, state | `mobility/wheel_setpoints`, `mobility/autotune/status`, see [auto-tuner](auto-tuner.md) |
| 4 | `wheel_controller` | `mobility/wheel_setpoints`, `mobility/wheel_feedback`, `safety/estop`, `mobility/steer_mode` | `mobility/effort_cmd`: effort from -1 to 1 for each of the eight joints, and `mobility/state` |
| 4a | `wheel_controller` in `control_mode: dynamic` | `imu/data`, the currents in `mobility/wheel_feedback` | `mobility/guard`, `mobility/slip`, `mobility/slope`, see [dynamic-mode](dynamic-mode.md) |
| 5 | drive adapter of the target | `mobility/effort_cmd`, `safety/estop` | `mobility/wheel_feedback`, `mobility/joint_states` |
| 6 | `wheel_odometry`, `mobility_health`, `model_joints` | feedback, effort, setpoints | `mobility/wheel_odom`, `mobility/health`, `joint_states` |

Step 5 is outside mobility. The real rover, Gazebo, Unity and the mock each have an adapter that takes the same effort and
returns the same feedback, so steps 1 to 4 and 6 are identical on every target.

## The loop

![swerve_kinematics, wheel_controller and the adapter in a closed loop with the timers and timeouts of mobility](diagrams/loop.svg)

*Command and feedback as topics. The timings shown are those of the two mobility nodes.*

| Timing | Value | Parameter and file |
|---|---|---|
| `swerve_kinematics` step | 100 Hz | `update_rate`, `configs/mobility/nodes/steering.yaml` |
| `wheel_controller` step | 100 Hz | `update_rate`, `configs/mobility/nodes/loops.yaml` |
| `cmd_vel` counts as zero after | 0.5 s | `command_timeout`, `steering.yaml` |
| Feedback of a joint counts as stale after | 0.2 s | `feedback_timeout`, `loops.yaml` |
| Setpoints count as stale after | 0.3 s | `setpoint_timeout`, `loops.yaml` |
| `mobility/state` | 10 Hz and at each change | `state_rate`, `loops.yaml` |

With `sync_to_feedback: true` (Unity lockstep) `wheel_controller` runs its loops once per feedback message instead of on its
timer, and sends the effort with the stamp of that feedback.

## Frames and signs

Angles are in rad, positive to the left. Speeds are positive forward. Body commands have x forward and y left. The wheel
order is `fl`, `fr`, `bl`, `br`. A `JointState` of the drive lists the steering joints first, then the drive joints, each
group in that wheel order (`rover_drive_joints/joint_names.py`).

Odometry is published in `odom` with child frame `base_footprint`. Wheel feedback carries `frame_id` `base_link`.
