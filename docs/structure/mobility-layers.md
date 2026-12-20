# The layers of mobility

What is inside each layer of the drive stack, how the simulators stand in for the lower two layers and where each
value lives. How the layers fit together and which topics connect them: [mobility.md](mobility.md).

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

### How the calibration finds each value

The windows of [rover_joints](../../src/hardware/joints/rover_joints/README.md#calibrate-a-wheel) fit these values from
recorded samples of the board. The steering encoder is taken as the true angle.

| Value | How it is found |
|---|---|
| `magnet_zero` | the circular mean of about 0.5 s of the magnet at rest with the wheel straight, in the direction of `magnet_sign` |
| `magnet_sign`, `quad_sign` | a short run with a known duty: a sensor that counts up with a positive command has sign 1 |
| `harmonic_a1` to `harmonic_b2` | the error of the magnet against the encoder over a sweep, the mean of both directions, as `a1 cos x + b1 sin x + a2 cos 2x + b2 sin 2x`; a check on the last 30 % of the samples must agree |
| `backlash` | how far the motor turns back after each turn around before the magnet on the output follows, the mean over the turn arounds |
| `gyro_sign`, `gyro_scale` | the rate sensor against the speed of the encoder while the steering turns |
| `coupling` | drive counts that one steering turn adds through the bevel gears: a line fit of the still drive's count against the steering turns |
| `counts_per_turn` | the counts moved by hand over a known number of turns, divided by the turns |
| `r_encoder`, `r_magnet`, `r_rate` | the spread of each sensor with the wheel at rest |
| `q_angle`, `q_rate` | a two-pass grid search: the filter is replayed over the busiest 20 s of the moving recording, encoder left out; the values closest to the encoder win |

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
