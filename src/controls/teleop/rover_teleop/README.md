# rover_teleop

Operator input to commands, for the drive base and the arm. One input controls everything: the joystick, the
keyboard window or the keyboard in a terminal, never two at once.

![One input, joystick or keyboard, gives the drive commands, the arm intent and the calls for the brake](diagrams/teleop_flow.svg)

The operator controls one **context** at a time, drive or arm, and switches with a button or the key `M`. The drive
sends `cmd_vel_teleop` (to `twist_mux`), `mobility/steer_rate_cmd` and the steering mode request
`mobility/set_steer_mode` (to `swerve_kinematics`). The arm sends only the operator's intent, one value
from -1 to 1 per arm axis on `arm/jog`, and asks for an arm mode through `arm/set_mode`. Both go to
`rover_arm_control`, which owns the top values, ramps, wrist mix and motor topics. After a brake release or a new
arm mode, `arm_joint_control` waits for an `arm/jog` at rest, so the teleop sends its few zeros again while the arm
input is at rest; a stick held then sends its deflection and no zero. Both call
`safety/brake_request` (`BrakeClient`) and follow `safety/brake`. The teleop holds no mode name and no limit: steering
modes come from `mobility/steer_modes`, arm modes from `arm/modes`, the speed limits from
`configs/mobility/limits.yaml`, every name and number from `config/`.

| Folder | Holds |
|---|---|
| `input/` | `JoyFrame`, `DeviceMap` (control to index), `StaleInput` |
| `shaping/` | `AxisShaper` (and `SlewLimiter` from `rover_node_kit`), `EdgeDetector`, `DeadMan`, `SpeedScale`, `CentreGate` |
| `arm/` | `ArmContext` (the axes, read from `ArmJog`), `ArmKeys` |
| `channels/` | `TwistChannel`, `RateChannel`, `IdleGate`, `ChoiceChannel` (steering or arm mode), `ArmJogChannel` |
| `mapping/` | `OperatorNode` base, `OperatorSettings`, `JoyMapperNode`, `LearnedModes`, `ContextSwitch`, `TeleopContext`, `DriveContext` |
| `keyboard/` | terminal and window front ends, `KeyboardNode` |
| `launching/` | `TeleopFiles`, the parameter files of a node |
| `config/` | `names.yaml`, `operator.yaml`, `contexts/drive.yaml`, `devices/{xbox,keyboard}.yaml` |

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
| in | `arm/mode`, `arm/modes` (latched) | `String`, `ArmModes` |
| in | `safety/brake`, `joy` (`teleop_joy` only) | `Bool`, `Joy` |
| out | `cmd_vel_teleop`, `mobility/steer_rate_cmd` | `TwistStamped`, `Float64` |
| out | `arm/jog` | `ArmJog` |
| out | `teleop/context` (`drive` or `arm`, latched) | `String` |
| service call | `safety/brake_request`, `mobility/set_steer_mode`, `arm/set_mode` | `SetBool`, `SetSteerMode`, `SetArmMode` |

`contract.yaml` holds the QoS and notes.

The stick shaping, drawn: [docs/mobility/operator-input](../../../../docs/mobility/operator-input.md).

## Controls

Keyboard drive: `W` `S` drive, `A` `D` steer, `1` to `4` pick a mode from the list, `C` sweeps the wheels home,
`Space` stops, `Shift` boosts, the drive command ramps as the joystick's does, `X` is the brake, `M` switches context.
Keyboard arm: the key pairs of `devices/keyboard.yaml` (plus, minus), listed on the screen: `Y` `H` wrist roll,
`U` `J` wrist pitch, `I` `K` link base, `R` `F` shoulder, `T` `G` elbow, `Z` `V` gripper, `B` `N` gripper servo.

Joystick, the Logitech F310 with its switch on X (any Xbox style pad fits), by the numbers in
`devices/xbox.yaml`. The drive and the arm move at once (`drive_and_arm`), and no dead man is held:

| Control | Moves |
|---|---|
| Left stick | the drive, as `W` `A` `S` `D`: up and down drive, left and right turn or crab by the mode |
| Right stick | up and down: shoulder (linear actuator); left and right: link base, both motors |
| LT, RT | elbow back, forward |
| D-pad | left and right: gripper; up and down: gripper servo, push and pull, as a rate |
| X, B | wrist roll, anticlockwise and clockwise |
| Y, A | wrist pitch, forward and back |
| Back | next steering mode, once per press |
| Start | brake, and release |
| Logitech logo | asks `arm/set_mode` for the mode after the one in use on `arm/mode`; nothing until `arm/modes` is known |
| RB, LB | unused: the joystick drives the full range, a full stick is `max_speed`. `button_scale_up` and `button_scale_down` in `devices/xbox.yaml` give the drive speed scale buttons back |

Each arm axis in the file is a stick axis, a button pair or a trigger pair (`axis_`, `buttons_`, `triggers_`,
`invert_`). `rover_arm_control` mixes wrist pitch and roll into the two wrist motors. `drive_and_arm: false` brings back the context button, and `require_deadman`
the dead man.

## Behaviour

- A dead man let go, or `joy` lost for `joy_timeout`, slows the drive to zero at `stop_decel` without engaging the
  brake. The arm intent goes to zero with the `brake` field of `ArmJog` set, and `rover_arm_control` ramps down.
  A few zeros go out and the node falls quiet, so a mux or a board timeout takes over. Input ages run on wall time.
- A switch stops the old context once. The new one waits until sticks are centred or keys are let go.
- While the brake is on, zero is sent all the time. A press only asks `rover_safety`, which answers, and a refusal is
  logged. A brake button already down in the first `joy` message may engage the brake, never releases it.
- A brake press zeroes the outputs at once. If `safety/brake_request` is not up, the request is sent again every tick
  until it is answered, the outputs stay zero, and the window and the terminal show `STOP NOT SENT` (the log says it
  too). A release is sent once and never retried.
- The number keys pick a steering mode in the drive context only, as the mode button of the joystick does.
- In ackermann the turn flips when going backwards, as a car steers: back and left swings the rear to the left.
  The joystick squares its left stick (`square_stick`), so a full diagonal is full speed and full turn, as two keys.
- After a release the drive waits for a new zero. A button down in the first `joy` message does nothing else.
- `Q` or Ctrl-C sends one zero on every output used before the node leaves.

## Not done, and why

- Which way each arm axis turns is not yet checked on the arm; the inverts are here, the wrist mix and the motor
  directions in `configs/arm`.

## A new context

There are two, `DriveContext` and `ArmContext`, and `OperatorNode` builds both. A third (drill, bio) adds a
folder like `arm/` with its `TeleopContext`, a file in `config/contexts/` if it has gains, a channel like `ArmJogChannel`
and its name in `OperatorNode`. A new kind of output adds one class in `channels/`.

## Test

```bash
rover test rover_teleop
```

Suites: `src/tests/unit/controls/teleop/rover_teleop` (keys, shaping, contexts, launch file) and
`src/tests/ros2/controls/teleop/rover_teleop` (nodes with fake neighbours: arm, brake, idle, joystick stop,
shutdown). The flow is drawn from `diagrams/teleop_flow.flow.yaml` to `diagrams/teleop_flow.svg`.
