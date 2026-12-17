# Targets

Mock, Gazebo, Unity and the real rover run the same drive stack, `wheel_boards` of `rover_drive_control`
included. The target is what answers on the board topics: `hw/<w>/command` (`Stm32BoardCommand`) in, and
`hw/<w>/state` (`Stm32BoardState`) and `hw/<w>/health` (`BoardHeartbeat`) out, for the wheels `fr`, `fl`, `br`, `bl`.

| Target | What answers on the board topics | Where |
|---|---|---|
| real rover | the board nodes `<w>_board` of `rover_can_boards`, started by `rover_bringup`'s `hardware.launch.py` | `rover_can_boards` |
| Gazebo | `gazebo_adapter`, a board emulator | `rover_gazebo` |
| Unity | `unity_adapter`, a board emulator | `rover_unity` |
| mock | `mock_adapter`, a board emulator, with its own launch | `rover_fakes` |

On the real rover the hardware and the controls are two launches, run in two terminals (hardware first):

```
ros2 launch rover_bringup hardware.launch.py                          # buses, supervisor, board nodes
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy  # controls; arm:=true adds the arm
```

`mobility.launch.py` starts no hardware on any target; a simulator target needs no `hardware.launch.py`.

```
teleop, navigation -> twist_mux -> cmd_vel -> swerve_kinematics -> wheel_controller -> effort_cmd -> wheel_boards
                                          ^                    ^                                        |
                                          |                    +-- wheel_feedback and joint_states <----+
                                          |        hw/<w>/command v        ^ hw/<w>/state and hw/<w>/health
                                          |       BOARDS: board nodes (real) or the emulator of the simulator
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
| the target's file (`rover_fakes/config/mock_drive.yaml`, `rover_gazebo/config/gazebo_drive.yaml`, `rover_unity/config/unity_drive.yaml`, `configs/mobility/targets/real_drive.yaml`) | its `wheel_boards` block (deadband, `max_duty`, signs, pacing, timeouts), the parameters of the simulator's emulator (not the real rover's, its boards are in `configs/can/boards.yaml`), and only what differs from the shared files for any other node |
| `configs/mobility/names.yaml`, `configs/mobility/mux.yaml` | topic and service names applied as remaps, and the `twist_mux` sources and priorities |

## Units

| Where | Units |
|---|---|
| operator input (keys, sticks) | -1 to 1, scaled by the limits |
| `cmd_vel`, wheel setpoints, feedback, odometry, TF | SI (REP 103), as ROS tools and Nav2 require |
| `mobility/effort_cmd` | -1 to 1 per joint, the same on every target |
| board duty (`Stm32BoardCommand`) | -1 to 1 per motor (motor1 steering, motor2 drive), the same on every target |
| board state (`Stm32BoardState`) | steering angle in rad (`motor1.angle`, positive to the left), wheel speed in rad/s (`motor2.velocity`, positive forward), stamped with the sample time |
| actuator command | the target's own, made below the board topics: direction and PWM on the board, a joint torque from a motor model in a simulator |

`wheel_boards` rescales the effort with `deadband` and `max_duty` (one joint: `joints.<joint>.deadband`), with a
hysteresis (`start_effort` on, `stop_effort` off, held per joint) so a small noisy effort does not chatter, and sends the
duty to each board with the sign `cmd_sign` of the joint (`joints.<joint>.cmd_sign`). It does so on every target, with
the values of the target's file. A board emulator takes the duty as it comes, holds the boards' 200 ms command timeout
(`command_timeout`, an older command counts as zero) and turns it into the simulator's command through its motor model.
It reads the simulator's joints with their names, signs, scale and offset (`joints.<joint>.*` of the emulator) and
publishes them as board states, and `ready` health reports while it runs. The real board applies its own calibration on
the board (`calibration.invert` in `configs/can/boards.yaml`). So nothing above the board topics depends on the target.

## Unity

`domain:=unity` starts the ROS-TCP endpoint (package `rover_unity`) and `unity_adapter` (package `rover_unity`, the board emulator). `unity_control:=`
says who closes the wheel loops:

| Mode | Loops | Why |
|---|---|---|
| `setpoint` (default) | in Unity, a C# copy of the PID, tested against the Python one | Unity handles ROS messages once per rendered frame, about 10 per second in the editor, which makes loops over TCP oscillate |
| `effort` | in ROS, the board duties go to Unity as `unity/effort_cmd` | the same as every other target, fine at high frame rates |
| `twist` | Unity's own servos follow `cmd_vel` | no drive stack runs, only teleop |

In `setpoint` and `twist` mode the emulator ignores the board duties and still publishes the board states and health, so `wheel_boards` feeds `wheel_controller` as everywhere. In `setpoint` mode `wheel_controller` runs with `remote: true`. It still owns the gains and the safety states,
and tells Unity through `mobility/controller_config` and `mobility/controller_enable`. The brake holds the wheels as on the
other targets: the enable stays true while braking, so Unity's loops hold the wheels on the stopped setpoints, and
goes false when braking is not possible. Unity subscribes to the absolute names of `mobility/...`, so renaming
them with `names:=` breaks the bridge. Unity's own sensors are not on the stack's names yet.

## Adding a target

1. Make an emulator node in the target's package from `WheelBoardEmulator` of `rover_drive_adapter_kit`. It takes
   `hw/<w>/command` (`self.duties()` gives the duty of each of the eight joints, zero after `command_timeout`) and
   publishes `hw/<w>/state` and `hw/<w>/health`: fill `pos` (steering angle positive to the left), `vel` (wheel speed
   positive forward, rad and rad/s, joints `fl_steer` to `br_drive`) and `src_time`, call `mark_new(joints)`, then
   `publish_states()`. A simulator that reports its joints as a `JointState` calls `start_joint_state_ingest()` and
   sets the names and signs in `joints.<joint>.*`. Send `self.duties()` to the actuator and zero on exit.
2. Write its settings file in that package's `config`: a `wheel_boards` block (values as in
   `configs/mobility/targets/real_drive.yaml`, `feedback_source` names the target) and the emulator's own block, which
   lists every parameter of the emulator.
3. Add one line to `DOMAINS` in `mobility.launch.py`; it starts `wheel_boards` and the emulator.
4. Add it to `test_parameter_files.py` and run the acceptance drive, `ros2 run rover_tests scripted_drive.py`.

The wheel loops run in `wheel_controller`, in ROS. A target does not get its own copy of them.

## Rules for new work

- Parameters: one rule, in [parameters.md](parameters.md#one-rule).
- A limit lives in `limits.yaml` only.
- Topic names are relative in code and renamed by remapping, not by a parameter per topic.
- Anything that differs between targets belongs in the board emulator, in `wheel_boards`'s block of the target's file or below the board topics, not in a shared node.
- A value fixed by physics or a protocol is a value in YAML too.

## Not done yet

- A `names:=` file reaches estimation and navigation only through `pipeline.launch.py`. Their own launch files
  use the default names.
- Unity: lockstep with a link emulator, lidar, and the sensor topics of the Gazebo target (odometry, IMU, clock).
- The real rover has no startup for its sensors or autonomy yet.
- Gazebo without `pipeline.launch.py` has no `odom` frame: its tree starts at `base_footprint`.
