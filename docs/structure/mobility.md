# How mobility is built

Which package does what in the drive stack, which topics connect them and how the launch files start them. What is
inside each package, the simulators and where each value lives: [mobility-layers.md](mobility-layers.md). The arm in the
same shape is [arm.md](arm.md).

## The node graph

<p align="center"><img src="diagrams/rqt_graph_mobility.svg" alt="The nodes and topics of the drive stack on the real rover, as rqt_graph draws them"></p>

The graph shows the nodes of the drive on the real rover and the topics between them, as `rqt_graph` draws a running
system (`rover graph` opens the live one). The sections below explain each part of it.

## The idea in one picture

```text
   CONTROLS          what should each joint do?            src/controls/mobility
      |  ^
      |  |   mobility/effort_cmd  (down)
      |  |   mobility/joint_states (up)
      v  |
   JOINTS            what is each joint doing, really?     one of four, chosen by the target
      |  ^              real rover   wheel_joints      src/hardware/joints/rover_joints
      |  |              Gazebo       gazebo_adapter    src/simulation/rover_gazebo
      |  |              Unity        unity_adapter     src/simulation/rover_unity
      |  |              mock         mock_adapter      src/tests/support/rover_fakes
      v  |
   BOARDS            raw frames, no meaning                src/hardware/can (real rover only)
```

Three rules keep the layers apart:

1. **Controls know joints only.** They use radians, rad/s and an effort from -1 to 1. They never see a board, a
   count, a sign or a sensor.
2. **Joints are the only place that knows the hardware.** Signs, counts, gear ratios, zeros, filters and duty limits
   live there, in `configs/joints/`.
3. **Every target offers the same two topics.** Controls run unchanged on the rover, Gazebo, Unity and the mock.

## The launch files

The controls are the same four nodes on every target. Only the joints depend on the target, and one launch file holds
that difference.

<p align="center"><img src="diagrams/launch_files.svg" alt="hardware.launch.py or sim.launch.py includes joints.launch.py with its domain; teleop.launch.py and mobility.launch.py run beside it"></p>

```text
hardware.launch.py                   the real rover
  can, boards, bench
  joints.launch.py domain:=hardware    robot_state_publisher, wheel_joints
sim.launch.py sim:=gazebo|unity      a simulator
  gazebo.launch.py or endpoint.launch.py
  joints.launch.py domain:=gazebo|unity   robot_state_publisher, gazebo_adapter or unity_adapter
teleop.launch.py                     the brake and the operator input (rover_teleop)
mobility.launch.py parameters:=hardware|gazebo|unity
  twist_mux, swerve_kinematics, wheel_controller, wheel_odometry
```

`mobility.launch.py` has no target. `parameters:=<name>` loads `configs/mobility/parameters/<name>.yaml`, the gains and
odometry settings of that target. Each launch is started by the person in its own terminal, and the brake is in
`teleop.launch.py`. The commands and the arguments are in
[rover_bringup](../../src/bringup/rover_bringup/README.md#launch-files).

## The whole chain

```text
teleop / Nav2
   | cmd_vel                                    (twist_mux picks the source)
   v
swerve_kinematics ---- mobility/wheel_setpoints ----> wheel_controller
   body motion to 4 angles + 4 speeds                    8 PID loops
                                                         | mobility/effort_cmd
                                                         v
                                              wheel_joints  (or a simulator's adapter)
                                                         | hw/<w>/controls_command
                                                         v
                          safety/brake  ---->   <w>_command_mux   <---- hw/<w>/bench_command (Bench)
                                                         | hw/<w>/command      brake > Bench > controls
                                                         v
                                                   <w>_board  ---- CAN ---- STM32

STM32 ---- CAN ---- <w>_board ---- hw/<w>/state (raw) ----> wheel_joints ---- mobility/joint_states ---+
                                                                |                                       |
                                                                +-- mobility/joint_health (for people)  |
                                                                                                        |
   wheel_controller, swerve_kinematics (start angles), wheel_odometry, robot_state_publisher  <---------+
```

`<w>` is `fr`, `fl`, `br` or `bl`. A simulator's adapter stands in for everything from `wheel_joints` down.

## The contract between controls and joints

| Topic | Type | Direction | Content |
|---|---|---|---|
| `mobility/effort_cmd` | `sensor_msgs/JointState` | controls to joints | `effort` of each joint, -1 to 1 |
| `mobility/joint_states` | `sensor_msgs/JointState` | joints to controls | `position` in rad, `velocity` in rad/s |
| `mobility/joint_health` | `diagnostic_msgs/DiagnosticArray` | joints to people | every joint's value, age and reason, every cycle |
| `safety/brake` | `std_msgs/Bool` | to both | true stops |

The eight joints are `fl_steer`, `fr_steer`, `bl_steer`, `br_steer`, `fl_drive`, `fr_drive`, `bl_drive` and
`br_drive`. Steering is positive to the left and driving is positive forward, on every target.

**When `joint_states` is published**

- All four steering joints must be fresh. Otherwise nothing goes out in that cycle.
- A drive joint that is missing is left out of the message, and the rest still goes.
- `joint_health` always goes out, with a top row such as `not published: fl_steer magnet_missing`.

**What controls do about it**

- No `joint_states` for `feedback_timeout` (0.2 s): every effort is zero, and `mobility/state` gives the reason
  `no_joint_states`.
- A drive joint missing: that wheel runs on its feed forward alone, and the rover keeps driving.
- After such a stop, the command must be at rest once before the rover moves again.

So controls have one rule for lost data, and all the sensor reasons stay on the joint side.

## What stops a motor

Every command passes these checks on its way to a wheel.

<p align="center"><img src="diagrams/motor_command.svg" alt="The checks of wheel_controller, wheel_joints, the command mux, the board node and the STM32, with what each does when its check fails"></p>

The shoulder and the elbow run on ODrives, which have no such firmware. The CAN driver on the Raspberry Pi sends them
speed 0 after `command_timeout` (0.2 s, `configs/can/driver.yaml`). When the Pi itself stops, only the watchdog of the
ODrive can stop the axis. It is on (0.5 s) in the settings kept in `configs/joints/arm/odrive/`, and works once a person
has written them to both ODrives.
