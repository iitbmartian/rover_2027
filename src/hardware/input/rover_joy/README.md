# rover_joy

The joystick device. It runs the standard `joy_node` of the `joy` package, which publishes `joy`, and nothing
else. `rover_teleop` turns `joy` into commands.

```bash
ros2 launch rover_joy joy.launch.py
```

Device settings are in `config/joy.yaml`, the topic name in `config/names.yaml`.
