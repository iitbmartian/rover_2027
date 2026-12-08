# rover_teleop

Operator input to commands. The drive base is the one context today; arm and drill get their own later.

```mermaid
flowchart LR
    joy[rover_joy: joy] --> mapper[teleop_joy]
    keys[keyboard] --> front[teleop_rover, teleop_rover_gui]
    ctx[(context and config)] -.-> mapper
    ctx -.-> front
    mapper --> out{{channels}}
    front --> out
    out -->|cmd_vel, quiet when idle| drive[swerve_kinematics]
    out -->|mobility/steer_mode| drive
    out -->|mobility/steer_rate_cmd| drive
    out -->|mobility/estop_request| safety[rover_safety: estop]
    safety -->|mobility/estop| mapper
    safety -->|mobility/estop| front
    classDef input fill:#dbeafe,stroke:#1d4ed8,color:#000
    classDef teleop fill:#d4edda,stroke:#2e7d32,color:#000
    classDef safe fill:#f8d7da,stroke:#c62828,color:#000
    classDef other fill:#eeeeee,stroke:#555555,color:#000
    class joy,keys input
    class mapper,front,out,ctx teleop
    class safety safe
    class drive other
```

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
- An idle teleop sends `idle_zeros` zeros and then nothing, so a command mux can hand over. While idle,
  `swerve_kinematics` reports a silent `cmd_vel` on `mobility/diagnostics`.
- While the e-stop is on, zero is sent all the time.
- In explicit mode the steering rate goes on `mobility/steer_rate_cmd`; `cmd_vel` always means body motion.
- The e-stop button, `X` and the STOP button send a request to `rover_safety`, which decides. A button already
  down in the first `joy` message may stop, and never releases. Starting a teleop changes nothing.

## A new context

Add a `TeleopContext` (gains, modes, limits, names) beside `mapping/drive_context.py` and a file in
`config/contexts/`. A new kind of output adds one class in `channels/`.
