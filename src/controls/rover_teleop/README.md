# rover_teleop

Keyboard driving of the rover, in a terminal or in a window. Both use the same core, so they cannot differ.

## Run

```bash
ros2 run rover_teleop teleop_rover --ros-args --params-file <share>/config/teleop.yaml
ros2 run rover_teleop teleop_rover_gui --ros-args --params-file <share>/config/teleop.yaml
```

`W` `S` drive, `A` `D` steer, `1` to `5` pick ackermann, crab, spot, explicit or explicit PID. The window
reads real key presses and releases, so two keys can be held at once.

## Interfaces

See [`contract.yaml`](contract.yaml). Parameters are in `config/teleop.yaml`.
