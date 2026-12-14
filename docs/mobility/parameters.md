# Parameters

Every parameter file of the drive stack and the node that reads it. All files are ROS parameter files. A node started
without a value it needs stops and names the missing parameter and its file. Tuning guidance for the folder is in
[configs/mobility](../../configs/mobility/README.md).

## Load order

A node loads these in order, and a later file wins:

1. `configs/mobility/limits.yaml`
2. `configs/mobility/estop_timeout.yaml` (nodes that follow the e-stop with a timeout)
3. the node file in `configs/mobility/nodes/`, then for `wheel_controller` `configs/mobility/nodes/dynamic.yaml`
4. the file of the target (`configs/mobility/targets/real_drive.yaml`, or the file in the package of the simulator or the fakes)
5. `extra_params`, then the clock setting, then the files `mobility.launch.py` writes (see the last table)

## Files

| File | Read by | Holds |
|---|---|---|
| `configs/mobility/limits.yaml` | every node that commands motion | speed and angle limits |
| `configs/mobility/estop_timeout.yaml` | `swerve_kinematics`, `wheel_controller`, the real adapter | the silent e-stop limit |
| `configs/mobility/nodes/steering.yaml` | `swerve_kinematics` | modes, ramps, timeouts |
| `configs/mobility/nodes/loops.yaml` | `wheel_controller` | loop gains, timeouts, brake switches, `control_mode`, `gain_changes` |
| `configs/mobility/nodes/dynamic.yaml` | `wheel_controller` | the add-ons of the dynamic mode: [dynamic-mode](dynamic-mode.md), [park-retreat-and-guard](park-retreat-and-guard.md) |
| `configs/mobility/nodes/autotune.yaml` | `autotune` | the auto tuner: [auto-tuner](auto-tuner.md) |
| `configs/mobility/nodes/odometry.yaml` | `wheel_odometry` | frames, covariance |
| `configs/mobility/nodes/health.yaml` | `mobility_health` | report timing and timeouts |
| `configs/mobility/targets/real_drive.yaml` | the real rover | overrides of `wheel_controller`, `wheel_odometry` and `autotune`; the adapter blocks are documented by their packages |
| `configs/mobility/mux.yaml` | `twist_mux` | sources, priorities, lock |
| `configs/mobility/names.yaml` | `mobility.launch.py` | exact topic and service names |
| `configs/mobility/board_health.yaml` | the real adapter | board health pair, documented by [rover_actuators](../../src/hardware/rover_actuators/README.md) |
| `src/controls/mobility/rover_drive_control/config/model.yaml` | `model_joints` | suspension joints |
| `src/controls/mobility/rover_drive_control/config/names.yaml` | the launch files | placeholder to name map of each node |
| `src/controls/safety/rover_safety/config/estop.yaml` | `estop` | hold-off, rate, start state |

## limits.yaml

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `max_speed` | 0.6 | m/s | top speed: the rated load speed of the drive motor (0.79 m/s with no load) |
| `max_yaw_rate` | 1.0 | rad/s | yaw rate, ackermann and crab |
| `max_spin_rate` | 0.7854 | rad/s | spin rate, spot |
| `min_turn_radius` | 0.8 | m | tightest ackermann arc |
| `steer_limit` | 1.5708 | rad | steering joint range |

A target file may only lower a limit (raise `min_turn_radius`). `max_speed` is read by:

| Reader | Use |
|---|---|
| `swerve_kinematics` (`SwerveLimits`, `SwerveSolver`) | clamps the solved wheel speeds; with `speed_ramp_time` (1.2 s) the ramp is about 0.5 m/s^2 |
| `rover_teleop` (drive context) | full stick is `max_speed`, times `speed_scale` |
| `rover_nav2` (`rover_values.py`, `capped`) | no tuned speed goes above it; its 0.5 m/s (0.25 m/s in the sim file) stay |
| `mobility.launch.py` | refuses a target file that raises it |

`test_speed_limit_readers.py` pins the value, its relation to the motor data and these readers. The code default of
`SwerveLimits.max_wheel_turn_rate` is 2.0 rad/s and `steering.yaml` overrides it to 1.0 rad/s; the file wins in every launch.

## estop_timeout.yaml, mux.yaml, board_health.yaml

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `estop_timeout` | 1.5 | s | no `safety/estop` message for this long counts as an e-stop; 0 is off; use 1 or more because the node publishes at 2 Hz |
| `twist_mux.use_stamped` | true | | `TwistStamped` in and out |
| `twist_mux.topics.teleop` | `cmd_vel_teleop`, priority 100, timeout 0.5 s | | operator |
| `twist_mux.topics.navigation` | `cmd_vel_nav`, priority 10, timeout 0.5 s | | autonomy |
| `twist_mux.locks.estop` | `safety/estop`, priority 255, timeout 0 | | true blocks every input; timeout 0 never ages |
| `require_health` | true | | board health gate of the real adapter |
| `health_timeout` | 2.0 | s | older board health counts as none |

## steering.yaml (`swerve_kinematics`)

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `update_rate` | 100.0 | Hz | setpoint timer |
| `command_timeout` | 0.5 | s | `cmd_vel` or `steer_rate_cmd` older than this counts as zero |
| `diagnostics_rate` | 2.0 | Hz | `mobility/cmd_vel` status |
| `release_settle` | 0.2 | s | a zero command this soon after an e-stop release does not end the wait |
| `zero_command` | 0.001 | m/s, rad/s | a command this small on every axis asks for no motion |
| `mode` | `ackermann` | | mode at start, one of `modes` |
| `modes` | `[ackermann, crab, spot, explicit]` | | modes offered, in operator order |
| `mode_map` | see [steering-modes](steering-modes.md) | | role of x, y, yaw in each mode |
| `kinematics_file` | `""` | path | wheel geometry; empty means `rover_description/config/rover_kinematics.yaml` |
| `cmd_vel_stamped` | true | | `TwistStamped`; false reads `Twist` |
| `seed_from_feedback` | true | | start steering from the measured angles |
| `feedback_msg` | `wheel_feedback` | | or `joint_states` |
| `max_wheel_turn_rate` | 1.0 | rad/s | speed of a steering setpoint; the axis turns at 1.63 rad/s with no load |
| `speed_ramp_time` | 1.2 | s | standstill to `max_speed` |
| `steer_ramp_time` | 0.8 | s | yaw rate lock to lock |
| `explicit_max_steer_angle` | 1.5708 | rad | clamp of the shared angle |
| `explicit_max_steer_rate` | 1.0 | rad/s | ceiling of the sweep |
| `hold_epsilon` | 0.001 | m/s | a slower wheel holds its angle |

## loops.yaml (`wheel_controller`)

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `update_rate` | 100.0 | Hz | loop timer |
| `control_mode` | `classic` | | `classic`: the eight PIDs; `dynamic`: with the add-ons of `dynamic.yaml`, needs `remote: false`; read at start |
| `gain_changes` | false | | true: a gain may be set while running, checked like a start value and applied without a jump (`autotune:=true` sets it) |
| `feedback_timeout` | 0.2 | s | older feedback gives zero effort; `mobility_health` reads this value |
| `setpoint_timeout` | 0.3 | s | older setpoints are stale |
| `stale_brake` | true | | stale setpoints with fresh feedback hold the wheels still; false only cuts the effort |
| `estop_brake` | true | | an e-stop holds the wheels still; false only cuts the effort |
| `cos_scaling` | true | | drive target times cos(steering error) |
| `steer_release` | 0.0 | rad | a parked wheel rolls free while it steers more than this; 0 is off |
| `stale_log_period` | 5.0 | s | longest repeat of the lost-feedback log line for a wheel |
| `diagnostics_rate` | 5.0 | Hz | `mobility/diagnostics` |
| `state_rate` | 10.0 | Hz | `mobility/state`, also sent at each change |
| `feedback_msg` | `wheel_feedback` | | or `joint_states` |
| `remote` | false | | true: the loops run elsewhere, this node publishes settings and an enable |
| `remote_reset_time` | 0.1 | s | remote: enable stays false this long when a brake ends |
| `remote_config_period` | 1.0 | s | remote: settings are sent again this often |
| `sync_to_feedback` | false | | run the loops once per feedback message |
| `sync_max_dt` | 0.25 | s | largest time step with `sync_to_feedback` |

Gains are in groups `steer` and `drive`, and any joint (`fl_drive`, `br_steer`, ...) may carry its own group. The effort is a duty,
so a gain is duty per rad or per rad/s.

| Gain | `steer` | `drive` | Meaning |
|---|---|---|---|
| `kp` | 2.5 | 0.3 | proportional |
| `ki` | 0.8 | 1.0 | integral |
| `kd` | 0.05 | 0.0 | on the measured rate |
| `kv` | 0.0 | 0.19 | duty per unit of setpoint (drive: 1 / no load speed of 5.3 rad/s) |
| `ks` | 0.0 | 0.016 | duty to overcome static friction |
| `kr` | 0.61 | 0.0 | duty per unit of setpoint rate (steering: 1 / no load speed of 1.63 rad/s) |
| `i_limit` | 0.3 | 0.5 | integrator clamp |
| `hold_i_limit` | unset | 0.3 | integrator clamp at a zero setpoint |
| `d_filter_tau` | 0.01 s | 0.02 s | low pass of the D term |
| `deadzone` | 0.002 rad | 0.0 | smaller error counts as zero |
| `zero_setpoint_eps` | 0.001 | 0.001 | smaller setpoint counts as zero |
| `slew_rate` | 0.0 | 0.0 | 1/s, 0 is off |
| `out_limit` | 1.0 | 1.0 | at most 1 |

A gain group is read at start; with `gain_changes: true` a later change is accepted when it passes the same checks. A negative or
non-finite gain is refused.

The gains follow the motors of `rover_description/config/rover_motors.yaml` and are duty per rad or per rad/s. The steering gains
are stable on the model up to 150 ms of feedback delay. The earlier gains (`kp` 14.7, `ki` 4.9, `kd` 0.49) are unstable from about
50 ms and the real chain has about 100 ms; why and how to recalculate are in
[targets/README](../../configs/mobility/targets/README.md). Gazebo (`kp` 3.9, `ki` 2.45, `kd` 0.15) and Unity keep their own
steering gains in their target files.

Each group also takes the options of the PID, all off at their defaults. The auto tuner sets them; see
[pid/README](../../src/controls/mobility/rover_drive_control/rover_drive_control/pid/README.md):

| Option | Default `steer` | Default `drive` | Unit | Meaning |
|---|---|---|---|---|
| `ref_delay`, `ref_tau` | 0.0, 0.0 | 0.0, 0.0 | s | 2-DOF reference delay and lag; both 0 is off |
| `kf`, `kf_band` | 0.0, 0.005 | 0.0, 0.005 | duty, rad or rad/s | friction push towards the target outside the band; `kf` 0 is off |
| `sp_k`, `sp_tau`, `sp_delay` | 0.0, 0.0, 0.0 | 0.0, 0.0, 0.0 | rad/s per duty, s, s | Smith predictor model; `sp_k` 0 is off |

## odometry.yaml (`wheel_odometry`)

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `odom_frame` | `odom` | | parent frame |
| `base_frame` | `base_footprint` | | child frame |
| `kinematics_file` | `""` | path | as in `steering.yaml` |
| `publish_tf` | false | | publish the transform |
| `feedback_msg` | `wheel_feedback` | | or `joint_states` |
| `twist_covariance` | `[0.01, 0.01, 0.02]` | (m/s)^2, (m/s)^2, (rad/s)^2 | variance of vx, vy, wz |
| `max_integration_gap` | 0.5 | s | feedback further apart is not integrated |

## health.yaml (`mobility_health`)

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `publish_rate` | 2.0 | Hz | `mobility/health` |
| `rate_window` | 2.0 | s | window of the shown rates |
| `command_timeout` | 0.3 | s | a wheel joint missing from the effort command this long is stale |
| `setpoint_timeout` | 0.3 | s | setpoints silent after this |
| `cmd_vel_timeout` | 0.5 | s | `cmd_vel` silent after this |
| `zero_command` | 0.001 | m/s, rad/s | a `cmd_vel` this small asks for no motion |
| `feedback_msg` | `wheel_feedback` | | or `joint_states` |
| `cmd_vel_stamped` | true | | `TwistStamped` |
| `remote` | false | | commands are not judged |

The feedback timeout is `feedback_timeout` of `loops.yaml`.

## real_drive.yaml, mobility part

| Node | Parameter | Value | Unit | Reason |
|---|---|---|---|---|
| `wheel_controller` | `feedback_timeout` | 0.2 | s | four periods of 20 Hz wheel data |
| `wheel_controller` | `drive` | `kp` 0.05, `ki` 0.3, `ks` 0.0 | | lower gains for the delay of 20 Hz data |
| `wheel_controller` | `steer` | `kp` 2.5, `ki` 0.8, `kd` 0.05, `deadzone` 0.0873 rad (5 deg) | | stable for about 100 ms of feedback delay, repeated so the real target keeps them whatever the base file says; the deadzone accepts a steering error up to 5 deg |
| `wheel_odometry` | `publish_tf` | true | | no state estimator runs yet |
| `autotune` | `apply` | false | | identify and report only until a bench session signs it off |
| `autotune` | `drive.excitation.amps`, `rate` | [0.7, 1.4, 2.1] rad/s, 10 rad/s^2 | | about 0.1 to 0.3 m/s, ramps instead of steps |
| `autotune` | `drive.gate.verify_amp` | 1.0 | rad/s | smaller verification move |
| `autotune` | `domain` | `real` | | name in the report |

`control_mode` is not set, so the real rover runs `classic`. The gains are from datasheets and an assumed delay and have not been
checked on the rover; `test_real_drive_gains.py` pins the override and the deadzone.

The blocks for `drive_actuator` and `drive_sensor` in the same file belong to [rover_actuators](../../src/hardware/rover_actuators/README.md)
and [rover_sensors](../../src/hardware/rover_sensors/README.md). Other targets keep their file in their own package.

## model.yaml, estop.yaml, names

| File | Parameter | Default | Unit | Meaning |
|---|---|---|---|---|
| `model.yaml` | `kinematics_file` | `""` | path | wheel geometry |
| `model.yaml` | `suspension_joints` | `[FLS_joint, FRS_joint, BLS_joint, BRS_joint]` | | model joints |
| `model.yaml` | `suspension_rest` | `[0.0, 0.0, 0.0, 0.0]` | rad | used until something reports the suspension |
| `estop.yaml` | `holdoff` | 0.7 | s | a release this soon after the last request is refused |
| `estop.yaml` | `publish_rate` | 2.0 | Hz | steady publishing |
| `estop.yaml` | `start_stopped` | false | | start with the stop on |
| `estop.yaml` | `estop_topic`, `request_service` | `safety/estop`, `safety/estop_request` | | names |

`config/names.yaml` of `rover_drive_control` maps the placeholders a node uses (`velocity_command`, `wheel_targets`, ...) to the
names of `configs/mobility/names.yaml`. To rename for one machine, pass `names:=<file>` to the launch file.

## Values the launch writes

| Condition | Node | Parameter | Value |
|---|---|---|---|
| `unity_control:=setpoint` | `wheel_controller`, `mobility_health` | `remote` | true |
| `lockstep:=true` | `wheel_controller` | `sync_to_feedback` | true |
| `estimation:=true` | `wheel_odometry` | `publish_tf` | false |
| `control_mode:=classic` or `dynamic` | `wheel_controller` | `control_mode` | the argument |
| `autotune:=true` | `wheel_controller` | `gain_changes` | true |
| `unity_control` not `effort` | `unity_adapter` | `publish_effort` | false |
