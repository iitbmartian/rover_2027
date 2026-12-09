# rover_teleop

Operator input to commands. The drive base is the one context today; arm and drill get their own later.

![Joystick and keyboard input become commands for twist_mux and swerve_kinematics, and requests for rover_safety](diagrams/teleop_flow.svg)

`rover_joy` publishes `joy` for `teleop_joy`. The keyboard drives `teleop_rover` and `teleop_rover_gui`. Each sends
`cmd_vel_teleop` to `twist_mux` (started by `rover_bringup`, which passes it on as `cmd_vel`),
`mobility/steer_mode` and `mobility/steer_rate_cmd` to `swerve_kinematics`, and `safety/estop_request` to the
`estop` node of `rover_safety`. The teleops follow its answer on `safety/estop`.

| Folder | Holds |
|---|---|
| `input/` | `JoyFrame`, `DeviceMap` (control to index), `StaleInput` |
| `shaping/` | `AxisShaper`, `SlewLimiter`, `EdgeDetector`, `DeadMan`, `SpeedScale` |
| `channels/` | `TwistChannel`, `RateChannel`, `IdleGate`, `ChoiceChannel`, `RequestChannel`, `JogChannel` (ready for arm and drill) |
| `mapping/` | `JoyMapperNode`, `OperatorNode`, `TeleopContext`, `DriveContext` |
| `keyboard/` | terminal and window front ends |
| `config/` | `names.yaml`, `devices/`, `contexts/drive.yaml` |

## Run

```bash
share=$(ros2 pkg prefix rover_teleop)/share/rover_teleop/config
files="--params-file $share/names.yaml --params-file $share/contexts/drive.yaml"
ros2 run rover_teleop teleop_rover --ros-args $files --params-file $share/devices/keyboard.yaml
ros2 run rover_teleop teleop_rover_gui --ros-args $files --params-file $share/devices/keyboard.yaml
ros2 launch rover_joy joy.launch.py
ros2 run rover_teleop teleop_joy --ros-args $files --params-file $share/devices/xbox.yaml
```

## Controls

Keyboard: `W` `S` drive, `A` `D` steer, `1` to `4` pick ackermann, crab, spot or explicit, `+` `-` change the
speed scale, `Space` stops, `X` is the e-stop. The window reads real key presses and releases, so two keys can be
held at once.
Joystick: hold the dead man button to drive. The numbers are in `config/devices/xbox.yaml` and are not confirmed
on the real pad.

## Behaviour

- Letting go of the dead man, or losing `joy` for `joy_timeout`, brakes at `stop_decel`.
- An idle teleop sends `idle_zeros` zeros and then nothing, so a command mux can hand over. `swerve_kinematics` takes
  those zeros as a deliberate stop. A teleop lost while asking for motion is warned about on `mobility/diagnostics`.
- While the e-stop is on, zero is sent all the time.
- After a release the drive waits for a new zero. Joystick: hold the dead man with the sticks centred, then push.
  Keyboard: the first press after a release may only end the wait; let go and press again.
- In explicit mode the steering rate goes on `mobility/steer_rate_cmd`; `cmd_vel` always means body motion.
- The e-stop button, `X` and the STOP button send a request to `rover_safety`, which decides. A button already
  down in the first `joy` message may stop, and never releases. Starting a teleop changes nothing.

## A new context

Add a `TeleopContext` (gains, modes, limits, names) beside `mapping/drive_context.py` and a file in
`config/contexts/`. A new kind of output adds one class in `channels/`.
