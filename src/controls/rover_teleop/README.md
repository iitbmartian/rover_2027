# rover_teleop

Driving the rover by keyboard, in a terminal or a window, or by joystick. All three use the same core.

## Run

```bash
ros2 run rover_teleop teleop_rover --ros-args --params-file <share>/config/teleop.yaml
ros2 run rover_teleop teleop_rover_gui --ros-args --params-file <share>/config/teleop.yaml
ros2 run joy joy_node --ros-args --params-file <share>/config/teleop.yaml
ros2 run rover_teleop teleop_joy --ros-args --params-file <share>/config/teleop.yaml
```

Keyboard: `W` `S` drive, `A` `D` steer, `1` to `4` pick ackermann, crab, spot or explicit,
`+` `-` change the speed scale. The window reads real key presses and releases, so two keys can be held at
once.

Joystick: hold the dead man button to drive. Buttons stop, change mode and change the speed scale. The
numbers are in `config/teleop.yaml` and are not confirmed on the real pad.

## E-stop

`X`, the STOP button of the window, or the joystick e-stop button. While it is on, the teleop sends zero.
The same control releases it. A press right after stopping is ignored, so a held key or a double click
leaves the rover stopped.

- Only a person releases. Starting a teleop changes nothing.
- It is a software stop over the network, on `mobility/estop`. The drive stack holds the wheels still. It does not cut motor power and does not
  replace a stop switch on the rover.
- A node that starts later learns of the stop only while the program that sent it is still running.

## Interfaces

See [`contract.yaml`](contract.yaml). Parameters are in `config/teleop.yaml`.
