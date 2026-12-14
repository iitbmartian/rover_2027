# Nodes

Every node of mobility, then the nodes next to it. Topic names are shown as the launch files remap them
(`configs/mobility/names.yaml`). QoS and rates of each topic are in [topics-and-messages](topics-and-messages.md), values in
[parameters](parameters.md). Unless a QoS is named, a publisher or subscriber uses a reliable, volatile queue of depth 10.

| Node | Package | Executable | Job | Logic in |
|---|---|---|---|---|
| `swerve_kinematics` | `rover_drive_control` | `swerve_kinematics` | `cmd_vel` and the steering mode to wheel setpoints | `steering/`, `rover_drive_kinematics/swerve` |
| `wheel_controller` | `rover_drive_control` | `wheel_controller` | wheel setpoints and feedback to effort, and the drive state | `loops/`, `pid/`, `outputs/` |
| `wheel_odometry` | `rover_drive_control` | `wheel_odometry` | body motion and pose from the wheels | `odometry/`, `rover_drive_kinematics/forward` |
| `model_joints` | `rover_drive_control` | `model_joints` | `joint_states` under the names of the robot model | `model/` |
| `mobility_health` | `rover_drive_control` | `mobility_health` | whether data and commands flow for every wheel | `health/` |
| `autotune` | `rover_drive_control` | `autotune` | one PID tuning run through `wheel_controller`, started in place of `swerve_kinematics` | `tuning/` |
| `estop` | `rover_safety` | `estop` | the one owner of `safety/estop` | `rover_safety/estop/` |
| `twist_mux` | `twist_mux` (upstream) | `twist_mux` | one `cmd_vel` from several sources | none, configured by `configs/mobility/mux.yaml` |

## swerve_kinematics

Turns a body velocity and the steering mode into steering angle, steering rate and wheel speed setpoints for the four wheels.

| | Topic | Type | Notes |
|---|---|---|---|
| in | `cmd_vel` | `geometry_msgs/TwistStamped` | `Twist` with `cmd_vel_stamped: false`. Body motion in every mode. Zero after `command_timeout` |
| in | `mobility/steer_rate_cmd` | `std_msgs/Float64` | explicit mode only, rad/s, left positive. Zero after `command_timeout` |
| in | `safety/estop` | `std_msgs/Bool` | live and latched subscription |
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | only to start the steering setpoints from the measured angles (`seed_from_feedback`) |
| out | `mobility/wheel_setpoints` | `sensor_msgs/JointState` | steering position (rad) and velocity (rad/s), drive velocity (rad/s); drive position is NaN |
| out | `mobility/steer_mode` | `std_msgs/String` | latched, at start and at each change |
| out | `mobility/steer_modes` | `rover_msgs/SteerModes` | latched, once at start |
| out | `mobility/steer_aim` | `std_msgs/Float64` | explicit mode only, shared steering angle in rad |
| out | `mobility/diagnostics` | `diagnostic_msgs/DiagnosticArray` | status `mobility/cmd_vel`, from the first `cmd_vel` on |
| service | `mobility/set_steer_mode` | `rover_msgs/srv/SetSteerMode` | see [steering-modes](steering-modes.md) |

| Item | Value |
|---|---|
| Parameters | `configs/mobility/nodes/steering.yaml`, `limits.yaml`, `estop_timeout.yaml` |
| Timers | setpoints every 1/`update_rate` (10 ms); diagnostics every 1/`diagnostics_rate` (0.5 s); e-stop silence check every `estop_timeout` / 4 |
| Silent `cmd_vel` | counts as zero after `command_timeout` (0.5 s); `mobility/cmd_vel` warns when the last command asked for motion |
| E-stop | the command gate closes and the ramped motion resets to zero. After the release the gate stays closed until a zero command arrives, and a zero in the first `release_settle` (0.2 s) does not count |
| Bad input | a `cmd_vel` or steer rate that is not finite is dropped with a warning every 2 s |
| Logic | `steering/steering_session.py`, `command_gate.py`, `steer_mode_registry.py`, `mode_switch.py`, `explicit_aim.py` |

## wheel_controller

Runs the eight loops (four steering position loops, four wheel speed loops), judges the safety state and owns the effort command. With `control_mode: dynamic` it adds the slope term, observers, slip detector, safety guard and park supervisor around the loops ([dynamic-mode](dynamic-mode.md)).

| | Topic | Type | Notes |
|---|---|---|---|
| in | `mobility/wheel_setpoints` | `sensor_msgs/JointState` | |
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | or `mobility/joint_states` with `feedback_msg: joint_states` |
| in | `safety/estop` | `std_msgs/Bool` | live and latched subscription |
| in | `mobility/steer_mode` | `std_msgs/String` | only to fill the drive state |
| in | `imu/data` | `sensor_msgs/Imu` | `control_mode: dynamic` only, with `slope_term` or `slip`; reliable, depth 50 |
| out | `mobility/effort_cmd` | `sensor_msgs/JointState` | effort from -1 to 1 in the `effort` field, eight joints |
| out | `mobility/state` | `rover_msgs/DriveState` | latched, at each change and at `state_rate` |
| out | `mobility/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `mobility/controller` and one status per joint; with the dynamic mode a joint status also holds the guard values |
| out | `mobility/controller_config` | `std_msgs/String` | `remote: true` only. JSON of the gains, latched, repeated every `remote_config_period` |
| out | `mobility/controller_enable` | `std_msgs/Bool` | `remote: true` only. Replaces the effort |
| out | `mobility/guard` | `rover_msgs/DriveGuard` | `control_mode: dynamic` with `parts.guard`, at `diagnostics_rate` |
| out | `mobility/slip` | `rover_msgs/DriveSlip` | `control_mode: dynamic`, while the slip detector has run, at `diagnostics_rate` |
| out | `mobility/slope` | `rover_msgs/SlopeEstimate` | `control_mode: dynamic`, while the slope term runs, at `diagnostics_rate` |

| Item | Value |
|---|---|
| Parameters | `configs/mobility/nodes/loops.yaml`, `estop_timeout.yaml`, `nodes/dynamic.yaml`, a target file after them (`targets/real_drive.yaml` on the real rover) |
| Timers | loops every 1/`update_rate` (10 ms); diagnostics every 1/`diagnostics_rate` (0.2 s); state every 1/`state_rate` (0.1 s); e-stop silence check every `estop_timeout` / 4 |
| Stale feedback | judged per wheel after `feedback_timeout` (0.2 s). That wheel gets zero effort and reset loops, the others keep driving. A stale steering joint also stops the drive loop of its wheel |
| Stale setpoints | after `setpoint_timeout` (0.3 s): `braking_stale` when setpoints came before and `stale_brake` is on, else `setpoints_stale` with zero effort |
| E-stop | `braking` (wheels held still) when `estop_brake` is on and some joint has fresh feedback, else `estop` with zero effort |
| On exit | sends zero effort (`remote`: enable false) |
| Run time changes | the timing values are fixed after start; a gain refuses a change unless `gain_changes: true` (`autotune:=true` sets it) |
| Control mode | `control_mode` (`classic` or `dynamic`) is read at start; `dynamic` is refused with `remote: true` |
| Dynamic reset | entering `running` or a braking state resets the loops and the dynamic mode, including the park supervisor |
| Logic | `loops/wheel_controller.py`, `drive_state.py`, `loop_inputs.py`, `loop_gains.py`, `stale_feedback.py`, `stale_log.py`, `remote_reset.py`, `pid/`, `dynamic/` |

States and their effect are in [safety-and-estop](safety-and-estop.md).

## wheel_odometry

Fits one body motion to the four wheels (least squares) and integrates it to a pose in the `odom` frame.

| | Topic | Type | Notes |
|---|---|---|---|
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | or `mobility/joint_states` with `feedback_msg: joint_states` |
| out | `mobility/wheel_odom` | `nav_msgs/Odometry` | `odom` to `base_footprint`, one message per feedback message |
| out | `tf` | `tf2_msgs/TFMessage` | `odom` to `base_footprint`, only with `publish_tf: true` |

| Item | Value |
|---|---|
| Parameters | `configs/mobility/nodes/odometry.yaml`; `publish_tf: true` in `targets/real_drive.yaml` |
| Timers | none, it runs on each feedback message |
| Missing data | a message without all four steering angles and four wheel speeds is skipped |
| Gap | feedback further apart than `max_integration_gap` (0.5 s) is not integrated |
| Covariance | twist variance from `twist_covariance` for x, y and yaw; 1e6 for z, roll and pitch; the pose covariance is zero |
| Logic | `odometry/pose_integrator.py`, `rover_drive_kinematics/forward/body_fit.py` |

## model_joints

Publishes `joint_states` for the robot model from the drive joints and the suspension, with the names and signs of the model.

| | Topic | Type | Notes |
|---|---|---|---|
| in | `mobility/joint_states` | `sensor_msgs/JointState` | the drive joints |
| in | `mobility/suspension_states` | `sensor_msgs/JointState` | from the Gazebo adapter, rest angles elsewhere |
| out | `joint_states` | `sensor_msgs/JointState` | one message per drive joint message |

| Item | Value |
|---|---|
| Parameters | `rover_drive_control/config/model.yaml`: `kinematics_file`, `suspension_joints`, `suspension_rest` (rad) |
| Timers | none |
| Missing data | the last value of every joint is kept, with no timeout |
| Logic | `model/model_joint_map.py` |

## mobility_health

Listens only and reports whether data comes from every wheel and commands go to every wheel. It commands nothing.

| | Topic | Type | Notes |
|---|---|---|---|
| in | `mobility/wheel_feedback`, `mobility/effort_cmd`, `mobility/wheel_setpoints`, `cmd_vel` | as above | arrival times only |
| in | `safety/estop`, `mobility/state` | `Bool`, `DriveState` | passed into the report |
| in | `mobility/diagnostics` | `diagnostic_msgs/DiagnosticArray` | the guard values of `wheel_controller`'s joints (`control_mode: dynamic`), kept for 2.0 s |
| out | `mobility/health` | `diagnostic_msgs/DiagnosticArray` | the drive first, then `fl`, `fr`, `bl`, `br`; with the dynamic mode each wheel row also holds the guard values of its two joints |

| Item | Value |
|---|---|
| Parameters | `configs/mobility/nodes/health.yaml`; the feedback timeout is read from `feedback_timeout` of `wheel_controller` in `loops.yaml` |
| Timers | report every 1/`publish_rate` (0.5 s) |
| Logic | `health/rules/` (`drive_health.py`, `drive_verdict.py`, `wheel_links.py`, `arrival_log.py`), `health/guard_values.py` |

States are in [health](health.md).

## autotune

Runs one tuning run of the eight loops: it publishes the wheel setpoints, logs what happens and changes the gains through the
parameters of `wheel_controller`. It then exits. Phases, limits and files are in [auto-tuner](auto-tuner.md).

| | Topic | Type | Notes |
|---|---|---|---|
| in | `mobility/wheel_feedback` | `rover_msgs/WheelFeedback` | or `mobility/joint_states` with `feedback_msg: joint_states`; reliable, depth 50 |
| in | `mobility/effort_cmd` | `sensor_msgs/JointState` | reliable, depth 50 |
| in | `mobility/state` | `rover_msgs/DriveState` | latched read; the run needs `RUNNING` |
| in | `safety/estop` | `std_msgs/Bool` | live and latched subscription, no silence watchdog |
| out | `mobility/wheel_setpoints` | `sensor_msgs/JointState` | every 1/`update_rate` (10 ms), in place of `swerve_kinematics` |
| out | `mobility/autotune/status` | `rover_msgs/AutotuneStatus` | phase, joint, warning flag, text of each line |
| service client | parameters of `wheel_controller` | | reads the gains, sets them atomically per joint |

| Item | Value |
|---|---|
| Parameters | `configs/mobility/nodes/autotune.yaml`, a target file after it (`domain`, `apply`, excitation sizes) |
| Timers | one tick every 1/`update_rate` (10 ms) |
| Failure | an e-stop, a drive that is not `running`, stale feedback, a tracking error, saturation or `max_duration` aborts the run, rolls back applied gains and exits with code 1 |
| On exit | zero setpoints |
| Logic | `tuning/run/tuning_run.py`, `run_apply.py`, `fit_job.py`, `tuning/gate/`, `tuning/model/`, `tuning/checks/` |

## estop

The one publisher of `safety/estop`. Documented in [rover_safety](../../src/controls/safety/rover_safety/README.md); the part
mobility depends on is in [safety-and-estop](safety-and-estop.md).

## twist_mux

The upstream `twist_mux` node, started by `rover_bringup` `mobility.launch.py` with `configs/mobility/mux.yaml`. It respawns
after 1 s when it exits. It runs on wall time.

## The next box: drive adapters

| Target | Node | Package |
|---|---|---|
| real rover | `drive_actuator` and `drive_sensor`, one process `drive_adapter` | [rover_actuators](../../src/hardware/rover_actuators/README.md), [rover_sensors](../../src/hardware/rover_sensors/README.md), joined in [rover_bringup](../../src/bringup/rover_bringup/README.md) |
| Gazebo | `gazebo_adapter` | [rover_gazebo](../../src/simulation/rover_gazebo/README.md) |
| Unity | `unity_adapter` | [rover_unity](../../src/simulation/rover_unity/README.md) |
| mock | `mock_adapter` | [rover_fakes](../../src/tests/support/rover_fakes/README.md) |

What they share is in [rover_drive_adapter_kit](../../src/controls/mobility/rover_drive_adapter_kit/README.md). Mobility
needs only that they read `mobility/effort_cmd` and publish `mobility/wheel_feedback` and `mobility/joint_states`.
