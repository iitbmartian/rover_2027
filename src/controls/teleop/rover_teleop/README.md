# rover_teleop

Operator input to commands, for the drive base and the arm. One input controls everything: the joystick, the
keyboard window or the keyboard in a terminal, never two at once.

![One input, joystick or keyboard, gives the drive commands, the arm commands and the calls for the e-stop](diagrams/teleop_flow.svg)

The operator controls one **context** at a time, drive or arm, and switches with a button or the key `M`. The drive
sends `cmd_vel_teleop` (to `twist_mux`), `mobility/steer_rate_cmd` and the steering mode request
`mobility/set_steer_mode` (to `swerve_kinematics`). The arm sends `wrist_commands`, `base_commands`,
`gripper_commands` and `arm_position_commands` (to `rover_actuators`). Both call `safety/estop_request`
(`EstopClient`) and follow `safety/estop`. The teleop holds no mode name and no limit: modes come from
`mobility/steer_modes`, the speed limits from `configs/mobility/limits.yaml`, every name and number from `config/`.

| Folder | Holds |
|---|---|
| `input/` | `JoyFrame`, `DeviceMap` (control to index), `StaleInput` |
| `shaping/` | `AxisShaper`, `SlewLimiter`, `EdgeDetector`, `DeadMan`, `SpeedScale`, `CentreGate` |
| `arm/` | `ArmContext`, `ArmOutputs`, `ArmMixer` (deflections to message fields), `ArmKeys` |
| `channels/` | `TwistChannel`, `RateChannel`, `IdleGate`, `ChoiceChannel`, `JogChannel` (any stamped message of jog values) |
| `mapping/` | `OperatorNode` base, `OperatorSettings`, `JoyMapperNode`, `LearnedModes`, `ContextSwitch`, `TeleopContext`, `DriveContext` |
| `keyboard/` | terminal and window front ends, `KeyboardNode` |
| `launching/` | `TeleopFiles`, the parameter files of a node |
| `config/` | `names.yaml`, `operator.yaml`, `contexts/{drive,arm}.yaml`, `devices/{xbox,keyboard}.yaml` |

## Run

```bash
ros2 launch rover_teleop teleop.launch.py input:=keyboard   # or keyboard_terminal, or joy
```

`input:=joy` includes `joy.launch.py` of `rover_joy` with the same `params`, `late_params`, `names` and
`use_sim_time`, then starts `teleop_joy`. A node started by hand loads `TeleopFiles("xbox").list()` (or
`"keyboard"`) with `--params-file`; one without them stops and names the missing parameter.

## Interfaces

| Direction | Name | Type |
|---|---|---|
| in | `mobility/steer_mode`, `mobility/steer_modes`, `mobility/steer_aim` | `String`, `SteerModes`, `Float64` |
| in | `safety/estop`, `joy` (`teleop_joy` only) | `Bool`, `Joy` |
| out | `cmd_vel_teleop`, `mobility/steer_rate_cmd` | `TwistStamped`, `Float64` |
| out | `wrist_commands`, `base_commands`, `gripper_commands`, `arm_position_commands` | `WristCommand`, `BaseCommand`, `GripperCommand`, `ArmCommand` |
| out | `teleop/context` (`drive` or `arm`, latched) | `String` |
| out | `teleop/arm_mode` (`joint` or `ik`, latched, joystick only) | `String` |
| service call | `safety/estop_request`, `mobility/set_steer_mode` | `SetBool`, `SetSteerMode` |

`contract.yaml` holds the QoS and notes.

## Controls

Keyboard drive: `W` `S` drive, `A` `D` steer, `1` to `4` pick a mode from the list, `C` sweeps the wheels home,
`Space` stops, `Shift` boosts, `+` `-` change the scale, `X` is the e-stop, `M` switches context.
Keyboard arm: the key pairs of `devices/keyboard.yaml` (plus, minus), listed on the screen.
Joystick, the Logitech F310 with its switch on X (any Xbox style pad fits), by the numbers in
`devices/xbox.yaml`. The drive and the arm move at once (`drive_and_arm`), and no dead man is held:

| Control | Moves |
|---|---|
| Left stick | the drive, as `W` `A` `S` `D`: up and down drive, left and right turn or crab by the mode |
| Right stick | up and down: shoulder (linear actuator); left and right: link base, both motors |
| LT, RT | elbow back, forward |
| D-pad | left and right: gripper; up and down: gripper servo, push and pull |
| X, B | wrist rotation, anticlockwise and clockwise |
| Y, A | wrist tilt, forward and back |
| Back | next steering mode, once per press |
| Start | e-stop, and release |
| Logitech logo | arm mode, joint or ik, announced on `teleop/arm_mode`; nothing takes the ik mode yet |
| RB, LB | drive speed scale up, down |

An arm control in the file is a stick axis, a button pair or a trigger pair (`axis_`, `buttons_`, `triggers_`).
The wrist rotation and tilt are mixed into the two wrist motors as a differential; `wrist_tilt_same_way` swaps
which one turns them the same way. `drive_and_arm: false` brings back the context button, and `require_deadman`
the dead man.

## Behaviour

- A dead man let go, or `joy` lost for `joy_timeout`, brakes at `stop_decel` (drive) or `arm_stop_ramp` (arm).
  A few zeros go out and the node falls quiet, so a mux or a board timeout takes over. Input ages run on wall time.
- A switch stops the old context once. The new one waits until sticks are centred or keys are let go.
- While the e-stop is on, zero is sent all the time. A press only asks `rover_safety`, which answers, and a refusal is
  logged. A stop button already down in the first `joy` message may stop, never releases.
- A stop press zeroes the outputs at once. If `safety/estop_request` is not up, the stop is sent again on every tick
  until it is answered, the outputs stay zero, and the window and the terminal show `STOP NOT SENT` (the log says it
  too). A release is sent once and never retried.
- The number keys pick a steering mode in the drive context only, as the mode button of the joystick does.
- In ackermann the turn flips when going backwards, as a car steers: back and left swings the rear to the left.
  The joystick squares its left stick (`square_stick`), so a full diagonal is full speed and full turn, as two keys.
- After a release the drive waits for a new zero. A button down in the first `joy` message does nothing else.
- The gripper servo is a position the operator moves; it stays where it is when everything stops.
- `Q` or Ctrl-C sends one zero on every output used before the node leaves.

## Not done, and why

- Wrist and link base: each has two motors, and no file says how they combine. The joystick mixes the wrist as a
  differential and moves both base motors together; the keyboard keeps a key pair for each motor. Which way each
  motor and joint turns is not yet checked on the arm.
- No arm kinematics or MoveIt: the commands are joint velocities. `arm.yaml` values are slow starting points.
- The receivers keep the limits (`odrive_actuator` `max_velocity`) and the arm boards stop on silence.

## A new context

There are two, `DriveContext` and `ArmContext`, and `OperatorNode` builds both. A third (drill, bio) adds a
folder like `arm/` with its `TeleopContext`, a file in `config/contexts/`, an outputs class like `ArmOutputs`
and its name in `OperatorNode`. A new kind of output adds one class in `channels/`.

## Test

```bash
rover test rover_teleop
```

Suites: `src/tests/unit/controls/teleop/rover_teleop` (keys, shaping, contexts, launch file) and
`src/tests/ros2/controls/teleop/rover_teleop` (nodes with fake neighbours: arm, e-stop, idle, joystick stop,
shutdown). The flow is drawn from `diagrams/teleop_flow.flow.yaml` to `diagrams/teleop_flow.svg`.
