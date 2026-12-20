# rover_teleop

Operator input to commands, for the drive base and the arm, and the software brake. One input controls everything: the
joystick, the keyboard window or the keyboard in a terminal, never two at once.

<p align="center"><img src="diagrams/teleop_flow.svg" alt="One input, joystick or keyboard, gives the drive commands, the arm intent and the calls for the brake"></p>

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
| `brake/` | the `brake` node and its latch: the one owner of `safety/brake` |
| `launching/` | `TeleopFiles`, the parameter files of a node |
| `config/` | `names.yaml`, `operator.yaml`, `brake.yaml`, `contexts/drive.yaml`, `devices/{xbox,keyboard}.yaml` |

## Run

```bash
ros2 launch rover_teleop teleop.launch.py input:=keyboard         # the brake and the window; or keyboard_terminal, joy
ros2 launch rover_teleop teleop.launch.py input:=none             # the brake alone
ros2 launch rover_teleop teleop.launch.py input:=joy brake:=false # an input on another computer than the brake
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
| out | `safety/brake` (`brake` only, latched) | `Bool` |
| service | `safety/brake_request` (`brake` only) | `SetBool` |
| out | `cmd_vel_teleop`, `mobility/steer_rate_cmd` | `TwistStamped`, `Float64` |
| out | `arm/jog` | `ArmJog` |
| out | `teleop/context` (`drive` or `arm`, latched) | `String` |
| service call | `safety/brake_request`, `mobility/set_steer_mode`, `arm/set_mode` | `SetBool`, `SetSteerMode`, `SetArmMode` |

`contract.yaml` holds the QoS and notes.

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
| X, B | wrist roll, anticlockwise and clockwise |
| Y, A | wrist pitch, forward and back |
| D-pad | left and right: gripper; up and down: gripper servo, which holds when let go |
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
- While the brake is on, zero is sent all the time. A press only asks the `brake` node, which answers, and a refusal is
  logged. A brake button already down in the first `joy` message may engage the brake, never releases it.
- A brake press zeroes the outputs at once. If `safety/brake_request` is not up, the request is sent again every tick
  until it is answered, the outputs stay zero, and the window and the terminal show `STOP NOT SENT` (the log says it
  too). A release is sent once and never retried.
- The number keys pick a steering mode in the drive context only, as the mode button of the joystick does.
- In ackermann the turn flips when going backwards, as a car steers: back and left swings the rear to the left.
  The joystick squares its left stick (`square_stick`), so a full diagonal is full speed and full turn, as two keys.
- After a release the drive waits for a new zero. A button down in the first `joy` message does nothing else.
- `Q` or Ctrl-C sends one zero on every output used before the node leaves.

## The brake

The `brake` node is the one publisher of `safety/brake` (reliable, transient local). Anyone asks through the service
`safety/brake_request` (`std_srvs/srv/SetBool`, `data` true stops, false releases) and gets an answer: `success` false
and a message when a release is refused.

<p align="center"><img src="diagrams/brake_latch.svg" alt="The brake node starts released. A stop request stops. A release request releases only when the request before it is older than holdoff, otherwise the state stays"></p>

- **One brake node runs on the network, on the rover.** Two would publish different states. A node that sees a second one
  logs an error every 5 s: start the other teleop with `brake:=false`.
- **Without a brake node nothing can brake.** The drive and the arm then count the brake as released and move.
- It is manual only: a person engages it (joystick Start, keyboard `X`, the dashboard button or the service).
- It starts released, also after it restarts (the launch starts it again 1 s after it dies), so a brake that was on when
  the node died is gone. The rover can move on the first teleop command after boot.
- A release closer than `holdoff` to the previous request is refused, so a held key or a double click leaves the rover
  stopped. Only a request releases.
- A client calls it with `BrakeClient` of `rover_node_kit` (`stop()`, `release()`), which does not block and logs the
  answer. A stop that finds the service down is sent again on every tick until it is answered; a release is sent once.
- Followers (`BrakeFollower` in `rover_node_kit`) keep the last state they heard, so a dead `brake` node leaves it as it
  is. The other stops of the drive and the arm (dead man button, stale commands, board timeouts) still apply.
- It is a software stop over the network. It does not cut motor power.

```bash
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # stop; false releases
```

| Key in `config/brake.yaml` | Value | Meaning |
|---|---|---|
| `brake_topic`, `request_service` | `safety/brake`, `safety/brake_request` | the state topic and the service |
| `holdoff` | 0.7 s | a release this soon after the last request is refused |
| `publish_rate` | 2.0 Hz | steady publishing on wall time, besides every change |

These have no value in code: the node started without `config/brake.yaml` stops and names the missing key.

## Check that it works

```bash
ros2 node list | grep -E 'brake|teleop|joy'                   # the brake and one input
ros2 topic echo safety/brake --once                            # false: released, true: engaged
ros2 topic echo teleop/context --once                          # drive or arm
ros2 topic hz cmd_vel_teleop                                   # while a key or stick is held
ros2 topic echo joy --once                                     # input:=joy: the pad reaches the node
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # engages; the answer says success
ros2 param get /brake holdoff                                  # 0.7
ros2 topic echo mobility/steer_modes --once                    # the modes the teleop offers
```

### Arguments

| Argument | Default | Meaning |
|---|---|---|
| `input` | `keyboard` | `keyboard` (window), `keyboard_terminal`, `joy` or `none` |
| `brake` | `true` | start the brake node; `false` when one runs already |
| `keyboard_prefix` | `gnome-terminal --wait --` | the terminal command `keyboard_terminal` runs in |
| `params`, `late_params`, `names`, `use_sim_time` | | as every launch of `NodeSettings` |

## Troubleshooting

| Symptom | Cause | What to do |
|---|---|---|
| the rover moves and nothing brakes | no `brake` node runs | `ros2 node list | grep brake`; start `teleop.launch.py` |
| `another node publishes the brake too: start the other teleop with brake:=false` (every 5 s) | two brake nodes | start the second teleop with `brake:=false` |
| a release answers `success: false` and `refused: released less than holdoff after the last request` | the release came within `holdoff` (0.7 s) of the last request | wait, then release again |
| the window shows `STOP NOT SENT` | `safety/brake_request` is not up, so the stop is sent again every tick | start the brake node |
| the rover does not move after a release | the drive waits for a zero command | let the stick or key go once |
| the joystick does nothing | `joy` is silent, or the pad is on another switch position | `ros2 topic echo joy`; the F310 switch on X |
| the drive stops by itself | `joy` lost for `joy_timeout` (0.5 s), or a dead man let go: the drive slows at `stop_decel` | check the link of the pad |
| the number keys do nothing | the arm context is active | `M` switches to the drive |
| `a parameter ... is not set` at start | a node started by hand without its files | give `TeleopFiles("xbox").list()` or `"keyboard"` with `--params-file` |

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

Suites: `src/tests/unit/controls/teleop/rover_teleop` (keys, shaping, contexts, brake latch, launch file) and
`src/tests/ros2/controls/teleop/rover_teleop` (nodes with fake neighbours: arm, brake, idle, joystick stop,
shutdown). The flow is drawn from `diagrams/teleop_flow.flow.yaml` to `diagrams/teleop_flow.svg`, the latch from `diagrams/brake_latch.flow.yaml`.
