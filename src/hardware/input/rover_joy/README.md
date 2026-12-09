# rover_joy

The joystick device. It runs the standard `joy_node` of the `joy` package, which publishes `joy`, and nothing
else. `rover_teleop` turns `joy` into commands.

```bash
ros2 launch rover_joy joy.launch.py
```

Device settings are in `config/joy.yaml`, the topic name in `config/names.yaml`.

## Status

Built. `joy.launch.py` starts `joy_node` with `config/joy.yaml` and the topic name from `config/names.yaml`.
The launch test is in `src/tests/ros2/hardware/input/rover_joy`.

## Settings

| Setting | Value | Meaning |
|---|---|---|
| `device_id` | `0` | the first joystick the system lists |
| `deadzone` | `0.0` | no deadband here, `rover_teleop` applies it |
| `autorepeat_rate` | `20.0` Hz | `joy` is published at this rate while a stick is held |

## Test

```bash
rover test rover_joy
```

The package is listed with the other hardware packages in the [root README](../../../../README.md).
