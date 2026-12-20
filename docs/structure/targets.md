# Targets

Mock, Gazebo, Unity and the real rover run the same drive stack. The target is what answers below it: one adapter node
that takes `mobility/effort_cmd` (`JointState`, -1 to 1 per joint) and gives `mobility/joint_states` and
`mobility/joint_health` for the eight joints `fl_steer` to `br_drive`. Only `wheel_joints` knows boards, counts, zeros and signs.

| Target | The adapter | Where |
|---|---|---|
| real rover | `wheel_joints`, which commands the board nodes `<w>_board` (`hw/<w>/controls_command`) and reads `hw/<w>/state` and `hw/<w>/health` | `rover_joints`, with `rover_can_boards` below it |
| Gazebo | `gazebo_adapter`, over the simulator's own joints | `rover_gazebo` |
| Unity | `unity_adapter`, over the joints Unity sends | `rover_unity` |
| mock | `mock_adapter`, over a motor model, with its own launch | `rover_fakes` |

Each part is one launch in its own terminal. The controls are the same four nodes on every target (`mobility.launch.py`,
`parameters:=hardware|gazebo|unity`). Only `joints.launch.py domain:=hardware|gazebo|unity` depends on the target. It starts
`robot_state_publisher` and the adapter. `hardware.launch.py` includes it for the real rover and `sim.launch.py` for a
simulator. The commands of each target are in [rover_bringup](../../src/bringup/rover_bringup/README.md#launch-files).

```
ros2 launch rover_bringup hardware.launch.py                # buses, supervisor, board nodes, Bench, wheel_joints
ros2 launch rover_teleop teleop.launch.py input:=joy        # the brake and the operator input
ros2 launch rover_bringup mobility.launch.py                # the controls of the drive
ros2 launch rover_arm_control arm_nodes.launch.py           # the controls of the arm, when wanted
```

`mobility.launch.py` starts no hardware and no simulator on any target; a simulator target needs no `hardware.launch.py`.

```
teleop, navigation -> twist_mux -> cmd_vel -> swerve_kinematics -> wheel_controller -> effort_cmd -> ADAPTER
                                          ^                                 ^                          |
                                          |                                 +-- joint_states <---------+
                                          |       ADAPTER: wheel_joints (real, over the boards) or the adapter of a simulator
```

The names at and above the adapter are listed once, in
[interfaces.yaml](../../src/tests/ros2/system/interfaces.yaml), and the frames in
[frames.yaml](../../src/tests/ros2/frames.yaml). `robot_state_publisher` reads `mobility/joint_states` on every target but Gazebo, where it
reads the simulator's own `gz/joint_states`. `odom` to `base_footprint` belongs to the state estimator, and to
`wheel_odometry` where none runs.

## Which file holds what

| File | Holds |
|---|---|
| `configs/mobility/limits.yaml` | speeds, turn radius, steering range. A target may only lower them. Full stick or key means the target's own top speed |
| `rover_description/config/rover_motors.yaml` | gearbox, motor and encoder numbers for every adapter and the fake wheels |
| `rover_motor_model/config/joint_plants.yaml` | inertia and friction of the simulated joints (mock, Gazebo, Unity, fake wheels) |
| `configs/joints/mobility/` | the wheel hardware of the real rover: `wheels.yaml` (boards, signs, counts, gears, limits of the duty), `calibration/sensors.yaml`, `calibration/filter.yaml`, `calibration/runs.yaml` ([README](../../configs/joints/mobility/README.md)) |
| `configs/mobility/parameters/<name>.yaml` | the gains, odometry settings and top speed of one target, as `mobility.launch.py parameters:=<name>` loads them: `hardware`, `gazebo`, `unity`, and the two Unity modes `unity_effort` and `unity_lockstep` ([README](../../configs/mobility/parameters/README.md)) |
| `configs/mobility/nodes/` `steering.yaml`, `loops.yaml`, `odometry.yaml` | one drive node each (`swerve_kinematics`, `wheel_controller`, `wheel_odometry`), shared by every target, read through `rover_configs` |
| `rover_drive_control/config/names.yaml` | the exact name behind each placeholder of a drive node |
| `rover_teleop/config/` | operator input and the brake (`brake.yaml`), shared by every target |
| the target's file (`rover_fakes/config/mock_drive.yaml`, `rover_gazebo/config/gazebo_drive.yaml`, `rover_unity/config/unity_drive.yaml`) | the parameters of that target's adapter block only (deadband, `max_duty`, signs, timeouts, the simulator's joint mapping), and only what differs from the shared files for any other node. The real rover's boards are in `configs/can/boards.yaml`, its wheels in `configs/joints/mobility/` |
| `configs/mobility/names.yaml`, `configs/mobility/mux.yaml` | topic and service names applied as remaps, and the `twist_mux` sources and priorities |

## Units

| Where | Units |
|---|---|
| operator input (keys, sticks) | -1 to 1, scaled by the limits |
| `cmd_vel`, wheel setpoints, feedback, odometry, TF | SI (REP 103), as ROS tools and Nav2 require |
| `mobility/effort_cmd` | -1 to 1 per joint, the same on every target |
| `mobility/joint_states` | steering angle in rad (positive to the left, continuous: past 180 deg it reads 190 deg), wheel angle in rad and speed in rad/s (positive forward), the same on every target |
| board duty (`Stm32BoardCommand`, real rover only) | -1 to 1 per motor (motor1 steering, motor2 drive) |
| actuator command | the target's own, made below the board topics: direction and PWM on the board, a joint torque from a motor model in a simulator |

Every adapter rescales the effort with `deadband` and `max_duty` (one joint: `joints.<joint>.deadband`), with a
hysteresis (`start_effort` on, `stop_effort` off, held per joint) so a small noisy effort does not chatter, and gives the
duty to its wheels with the sign `cmd_sign` of the joint (`joints.<joint>.cmd_sign`), zero after `effort_timeout`. A
simulator's adapter turns the duty into the simulator's command through its motor model, and reads the simulator's joints
with their names, signs, scale and offset (`joints.<joint>.*`). `wheel_joints` sends the duty to the boards, which apply
their own calibration (`calibration.invert` in `configs/can/boards.yaml`), and turns the raw board values into joints:
signs, zeros, the steering filter and the drive counter are in `rover_joints` and nowhere else. So nothing above the
adapter depends on the target.

## Unity

`sim.launch.py sim:=unity` starts the ROS-TCP endpoint (`rover_unity` `endpoint.launch.py`), then `joints.launch.py domain:=unity`,
which starts the model and `unity_adapter`. `unity_control:=` of both launch files says who closes the wheel loops:

| Mode | Loops | Why |
|---|---|---|
| `setpoint` (default) | in Unity, a C# copy of the PID, tested against the Python one | Unity handles ROS messages once per rendered frame, about 10 per second in the editor, which makes loops over TCP oscillate |
| `effort` | in ROS, the duties go to Unity as `unity/effort_cmd` | the same as every other target, fine at high frame rates |
| `twist` | Unity's own servos follow `cmd_vel` | no drive stack runs, only teleop |

In `setpoint` and `twist` mode the adapter ignores the efforts and still publishes the joint states and health, so `wheel_controller` is fed as everywhere. In `setpoint` mode `wheel_controller` runs with `remote: true`. It still owns the gains and the safety states,
and tells Unity through `mobility/controller_config` and `mobility/controller_enable`. The brake holds the wheels as on the
other targets: the enable stays true while braking, so Unity's loops hold the wheels on the stopped setpoints, and
goes false when braking is not possible. Unity subscribes to the absolute names of `mobility/...`, so renaming
them with `names:=` breaks the bridge. Unity's own sensors are not on the stack's names yet.

## Adding a target

1. Make an adapter node in the target's package from `SimulatorAdapter` of `rover_drive_adapter_kit` (or `AdapterNode` when
   the target computes its wheels itself, as the mock does). `self.duties()` gives the duty of each of the eight joints,
   zero after `effort_timeout`. Fill `pos` (steering angle positive to the left), `vel` and `drive_pos` (wheel speed
   and angle, positive forward, rad and rad/s, joints `fl_steer` to `br_drive`) and `src_time`, call `mark_new(joints)`,
   then `publish_feedback()`. A simulator that reports its joints as a `JointState` takes them through `JointIngest` and
   sets the names and signs in `joints.<joint>.*`. Send `self.duties()` to the actuator and zero on exit.
2. Write its settings file in that package's `config`: the adapter's own block, which lists every parameter of the node.
3. Add one line to `DOMAINS` in `joints.launch.py` (the launch file of the adapter), a choice of `sim.launch.py` if it is a simulator,
   and the file `configs/mobility/parameters/<name>.yaml` with the gains of the target.
4. Add it to `test_parameter_files.py` and run the acceptance drive, `ros2 run rover_tests scripted_drive.py`.

The wheel loops run in `wheel_controller`, in ROS. A target does not get its own copy of them.

## Rules for new work

- Parameters: one rule, in [parameters.md](parameters.md#one-rule).
- A limit lives in `limits.yaml` only.
- Topic names are relative in code and renamed by remapping, not by a parameter per topic.
- Anything that differs between targets belongs in the target's adapter or below it, not in a shared node.
- A value fixed by physics or a protocol is a value in YAML too.

## Not done yet

- A `names:=` file does not reach estimation and navigation: `ekf.launch.py`, `slam.launch.py` and `navigation.launch.py`
  take no `names:=` and use the default names.
- Unity: lockstep with a link emulator, lidar, and the sensor topics of the Gazebo target (odometry, IMU, clock).
- The real rover has no startup for its sensors or autonomy yet. In Gazebo the autonomy parts are started by hand, see
  [autonomy in Gazebo](../../src/autonomy/rover_nav2/README.md#autonomy-in-gazebo).
- Gazebo without a state estimator has no `odom` frame: its wheel odometry publishes no transform, so the tree starts at
  `base_footprint`. Start `ekf.launch.py` to get `odom`.
