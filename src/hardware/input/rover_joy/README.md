# rover_joy

The joystick device. It runs the standard `joy_node` of the `joy` package, which publishes `joy`, and nothing
else. `rover_teleop` turns `joy` into commands.

```bash
ros2 launch rover_joy joy.launch.py
ros2 launch rover_joy joy.launch.py params:=/path/pad.yaml names:=/path/names.yaml use_sim_time:=false
```

Device settings are in `config/joy.yaml`, the topic name in `config/names.yaml`. The launch file takes the four
arguments `params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`, so another launch
file can include it. `rover_teleop` does so for `input:=joy`. A name given in `names` beats the one in `config/names.yaml`.

## Interfaces

| Direction | Topic | Type |
|---|---|---|
| out | `joy` | `sensor_msgs/msg/Joy` |
| in | `joy/set_feedback` (rumble, no publisher today) | `sensor_msgs/msg/JoyFeedback` |

`joy.launch.py` starts `joy_node` with `config/joy.yaml` and the topic name from `config/names.yaml`, on wall time.

## Settings

| Setting | Value | Meaning |
|---|---|---|
| `device_id` | `0` | the first joystick the system lists |
| `deadzone` | `0.0` | no deadband here, `rover_teleop` applies it |
| `autorepeat_rate` | `20.0` Hz | `joy` is published at this rate while a stick is held |

## Test

```bash
rover test rover_joy     # the launch test, src/tests/ros2/hardware/input/rover_joy
```

The package is listed with the other hardware packages in the [root README](../../../../README.md).
