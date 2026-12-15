# Targets

Mock, Gazebo, Unity and the real rover run the same drive stack. Only the adapter and its settings file
differ. Each adapter and its file are in the target's package: `rover_gazebo`, `rover_unity`, `rover_fakes` (mock,
with its own launch) or, for the real rover, `wheel_boards` in `rover_drive_control`, which commands the board nodes `<w>_board` of
`rover_can_boards` (started by `rover_bringup`'s `hardware.launch.py`) and reads their states.

```
teleop, navigation -> twist_mux -> cmd_vel -> swerve_kinematics -> wheel_controller -> effort_cmd -> ADAPTER -> actuators
                                          ^                    ^                            |
                                          +--- wheel_feedback and joint_states <------------+
```

The names at and above the adapter are listed once, in
[interfaces.yaml](../../src/tests/ros2/system/interfaces.yaml), and the frames in
[frames.yaml](../../src/tests/ros2/frames.yaml). `model_joints` publishes `joint_states` on every target; the
simulator's own joints are `gz/joint_states`. `odom` to `base_footprint` belongs to the state estimator, and to
`wheel_odometry` where none runs.

## Which file holds what

| File | Holds |
|---|---|
| `configs/mobility/limits.yaml` | speeds, turn radius, steering range. A target may only lower them. Full stick or key means the target's own top speed |
| `rover_description/config/rover_motors.yaml` | gearbox, motor and encoder numbers for every adapter and the fake wheels |
| `rover_motor_model/config/joint_plants.yaml` | inertia and friction of the simulated joints (mock, Gazebo, Unity, fake wheels) |
| `configs/mobility/nodes/` `steering.yaml`, `loops.yaml`, `odometry.yaml`, `health.yaml` | one drive node each (`swerve_kinematics`, `wheel_controller`, `wheel_odometry`, `mobility_health`), shared by every target, read through `rover_configs` |
| `rover_drive_control/config/` `model.yaml`, `names.yaml` | the wiring of `model_joints`, and the exact name behind each placeholder of a drive node |
| `rover_teleop/config/`, `rover_safety/config/brake.yaml` | operator input and the brake, shared by every target |
| the target's file (`rover_fakes/config/mock_drive.yaml`, `rover_gazebo/config/gazebo_drive.yaml`, `rover_unity/config/unity_drive.yaml`, `configs/mobility/targets/real_drive.yaml`) | its adapter's parameters (real: the `wheel_boards` block), and only what differs from the shared files for any other node |
| `configs/mobility/names.yaml`, `configs/mobility/mux.yaml` | topic and service names applied as remaps, and the `twist_mux` sources and priorities |

## Units

| Where | Units |
|---|---|
| operator input (keys, sticks) | -1 to 1, scaled by the limits |
| `cmd_vel`, wheel setpoints, feedback, odometry, TF | SI (REP 103), as ROS tools and Nav2 require |
| `mobility/effort_cmd` | -1 to 1 per joint, the same on every target |
| actuator command | the target's own, made by its adapter from the effort |

An adapter rescales the effort with `deadband` and `max_duty` (one joint: `joints.<joint>.deadband`), with a
hysteresis (`start_effort` on, `stop_effort` off, held per joint) so a small noisy effort does not chatter, then turns
it into its own command: a motor model to joint torque in a simulator, direction and PWM on the rover. Encoder
counts, offsets and directions are applied below the effort too (simulators: `joints.<joint>.sign` and `cmd_sign` in
the adapter; the rover's wheels: `cmd_sign` of `wheel_boards` in the target's file, and `calibration.invert` of the board in `configs/can/boards.yaml`, on the board), so nothing above the
adapter depends on the target.

## Unity

`domain:=unity` starts the ROS-TCP endpoint (package `rover_unity`) and `unity_adapter` (package `rover_unity`). `unity_control:=`
says who closes the wheel loops:

| Mode | Loops | Why |
|---|---|---|
| `setpoint` (default) | in Unity, a C# copy of the PID, tested against the Python one | Unity handles ROS messages once per rendered frame, about 10 per second in the editor, which makes loops over TCP oscillate |
| `effort` | in ROS, `unity/effort_cmd` to Unity | the same as every other target, fine at high frame rates |
| `twist` | Unity's own servos follow `cmd_vel` | no drive stack runs, only teleop |

In `setpoint` mode `wheel_controller` runs with `remote: true`. It still owns the gains and the safety states,
and tells Unity through `mobility/controller_config` and `mobility/controller_enable`. The brake holds the wheels as on the
other targets: the enable stays true while braking, so Unity's loops hold the wheels on the stopped setpoints, and
goes false when braking is not possible. Unity subscribes to the absolute names of `mobility/...`, so renaming
them with `names:=` breaks the bridge. Unity's own sensors are not on the stack's names yet.

## Adding a target

1. Make an adapter node in the target's package from `AdapterNode` of `rover_drive_adapter_kit` (`EffortIntake` on
   `FeedbackNode`). It gets `mobility/effort_cmd` with a watchdog
   and publishes `mobility/wheel_feedback` and `mobility/joint_states`: steering angle positive to the left,
   wheel speed positive forward, rad and rad/s, joints `fl_steer` to `br_drive`. Fill `pos`, `vel`, then call
   `publish_feedback()`. Send `self.duty(joint, effort)` to the actuator and zero on exit.
2. Write its settings file in that package's `config`. An adapter belongs to one target, so the file lists every parameter of the adapter.
3. Add one line to `DOMAINS` in `mobility.launch.py`.
4. Add it to `test_parameter_files.py` and run the acceptance drive, `ros2 run rover_tests scripted_drive.py`.

The wheel loops run in `wheel_controller`, in ROS. A target does not get its own copy of them.

## Rules for new work

- Parameters: one rule, in [parameters.md](parameters.md#one-rule).
- A limit lives in `limits.yaml` only.
- Topic names are relative in code and renamed by remapping, not by a parameter per topic.
- Anything that differs between targets belongs in the adapter or its file, not in a shared node.
- A value fixed by physics or a protocol is a value in YAML too.

## Not done yet

- A `names:=` file reaches estimation and navigation only through `pipeline.launch.py`. Their own launch files
  use the default names.
- Unity: lockstep with a link emulator, lidar, and the sensor topics of the Gazebo target (odometry, IMU, clock).
- The real rover has no startup for its sensors or autonomy yet.
- Gazebo without `pipeline.launch.py` has no `odom` frame: its tree starts at `base_footprint`.
