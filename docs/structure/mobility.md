# How mobility is built

Which package does what in the drive stack, what is inside each one, which topics connect them and how the launch files
start them. The arm in the same shape is [arm.md](arm.md).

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
ODrive can stop the axis. Whether it is on is unknown: a person checks it on both ODrives.

## Layer 1: controls, `src/controls/mobility`

```text
rover_drive_control/        the three nodes
  steering/                 swerve_kinematics: modes, command timeout, brake gate, mode switch
  loops/                    wheel_controller: the loops, drive state, what to do without joint_states
  pid/                      the PID itself and its gains
  odometry/                 wheel_odometry: body speed from the wheels, summed to a pose
  outputs/                  builds the effort, state and diagnostics messages
  settings.py               which config files each node loads

rover_drive_kinematics/     maths only, no ROS
  geometry/                 wheel positions and radius
  swerve/                   body motion to wheel angles and speeds, per mode
  forward/                  wheel angles and speeds back to body motion
  angles/                   angle wrapping and the shortest turn

rover_drive_joints/         the language both sides speak, no node
  joint_names.py            the eight names and their order
  messages/                 reads and writes JointState
  health/                   the publishing rule, the fixed reasons, the joint_health message

rover_drive_adapter_kit/    what every joint-side node shares, no node
  command/                  EffortIntake: timeout, deadband, largest duty
  feedback/                 FeedbackNode: publishes joint_states and joint_health by the same rule
  simulator/                SimulatorAdapter: reads a simulator's joints
  adapter_node.py           both halves in one base class
```

| Node | Reads | Publishes |
|---|---|---|
| `swerve_kinematics` | `cmd_vel`, `mobility/joint_states` (start angles), `safety/brake` | `mobility/wheel_setpoints`, `mobility/steer_mode` |
| `wheel_controller` | `mobility/wheel_setpoints`, `mobility/joint_states`, `safety/brake` | `mobility/effort_cmd`, `mobility/state`, `mobility/diagnostics` |
| `wheel_odometry` | `mobility/joint_states` | `mobility/wheel_odom`, and `odom` to `base_footprint` when the parameters file says so |

The wheel joints of the robot model are named like the drive's joints, so `robot_state_publisher` reads
`mobility/joint_states` with no node in between.

## Layer 2: joints, `src/hardware/joints/rover_joints`

```text
rover_joints/
  common/                   for every subsystem, nothing about wheels
    count_unwrap.py         a counter that wraps, made continuous
    board_clock.py          the board's short clock, turned into ROS time
    data_age.py             how old the newest sample is
    board_gate.py           is this board ready to be used
    send_pacer.py           when to send a command
  wheels/                   the node wheel_joints
    wheel_joints_node.py    topics in and out
    wheel_track.py          one wheel: raw values to angle and speed
    wheel_map.py            which board motor steers and which drives
    steering/               Kalman filter, gear play, do the sensors agree, end stops
    drive/                  drive counter, smoothed speed
    parameters/             which values are live, and their checks
  calibration/
    samples/                records board data
    fits/                   zero, signs, magnet error, play, gear coupling, counts per turn
    filter/                 the steering filter's noise, scored on a replay
    session/                runs the motors through the Bench, saves the YAML
  window/                   the calibration windows
    sensors/                rover calibrate sensors
    filter/                 rover calibrate filter
```

One wheel, from raw values to a joint state:

```text
steering encoder -> unwrap -> sign -> / counts per turn -------+
steering magnet  -> magnet correction -> zero -> sign ---------+-> Kalman filter -> steering angle and rate
gyro             -> sign, scale -------------------------------+
drive encoder    -> unwrap -> sign -> minus the gear coupling -> / counts per turn -> wheel angle and speed
```

## Layer 3: boards, `src/hardware/can`

| Part | Job |
|---|---|
| `rover_can_bus` | the CAN driver, the manager and the supervisor of each bus |
| `rover_can_boards`, node `<b>_board` | one board: frames to a message and back, heartbeat, config hash |
| `rover_can_boards`, node `<b>_command_mux` | brake, then Bench, then controls |
| `rover_bench` (in `src/hardware`) | `bench/run`: a person runs one board by hand |

Boards publish what the STM32 sent, unchanged. Only the current is turned into amps. This layer is shared by the
wheels and the arm, so the arm already has it.

## The simulators

Each adapter replaces layers 2 and 3. None of them imitates a board.

| Target | Node | Takes `effort_cmd` and | Where the joint values come from |
|---|---|---|---|
| Gazebo | `gazebo_adapter` | runs the motor model and sends a torque to each joint | `gz/joint_states` |
| Unity, effort mode | `unity_adapter` | sends eight duties to Unity | `unity/joint_states` |
| Unity, setpoint and twist mode | `unity_adapter` | ignores it: Unity runs its own loops | `unity/joint_states` |
| mock | `mock_adapter` | runs a simple motor in Python | its own motors |

All of them build on `SimulatorAdapter` or `AdapterNode`, so the effort timeout and the publishing rule are the same
code as on the rover. The simulators publish their true position on `odom`, as the ground truth.

## Where each value lives

| Folder | Holds | Changes when |
|---|---|---|
| `configs/can/` | frames, node ids, current sensors, the mux | a board or its firmware changes |
| `configs/joints/mobility/wheels.yaml` | motor map, counts, gear ratios, duty limits, timeouts | the wheel hardware changes |
| `configs/joints/mobility/calibration/` | zeros, signs, magnet error, play, coupling, filter noise | someone calibrates |
| `configs/mobility/` | limits, modes and timeouts of the controls, and the gains of each target in `parameters/` | someone tunes the driving |
| a simulator's own `config/` | the duty settings of its adapter | the simulator changes |

A quick test for a new value: if it would change when you swap a motor or a sensor, it belongs in `configs/joints/`. If
it would change when you want the rover to drive differently, it belongs in `configs/mobility/`.
