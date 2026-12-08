# rover_drive_control

The drive stack of the four wheel steer rover. The same nodes run on every target; only the
adapter and its settings file differ.

```
cmd_vel -> swerve_kinematics -> wheel_controller (8 PIDs) -> effort_cmd -> adapter -> motors
                                      ^------------- wheel_feedback ----------'
```

| Node | Does |
|---|---|
| `swerve_kinematics` | `cmd_vel` and the steering mode to wheel angles and speeds |
| `wheel_controller` | the eight loops, arming, e-stop and stale input checks |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_link` on the mock only |
| `estop` | owns `mobility/estop`: latches a stop request, releases only on an explicit release request; the launch starts it again if it dies, and it starts stopped |
| `teleop_rover`, `teleop_rover_gui`, `teleop_joy` | driving by keyboard in a terminal, in a window, or by joystick |

The adapters of every target (mock, Gazebo, Unity, real) are in `rover_actuators`.
Start it with `ros2 launch rover_bringup mobility.launch.py`.

## Safety

- Zero effort when disarmed, or when any joint's feedback or the setpoints are old.
- On e-stop the wheels are held still with the motors (`estop_brake`). Without feedback, or disarmed, the effort
  is cut instead.
- With `remote: true` (the loops run elsewhere, as in Unity) the same states apply. `mobility/controller_enable` is true while running
  and while braking, and false in every other state, so the loops elsewhere hold the wheels on the stopped
  setpoints of `swerve_kinematics` during an e-stop and cut the effort when braking is not possible.
- After an e-stop release the rover waits for a zero command or a new command stream. A zero in the first
  `release_settle` seconds does not count: a teleop that has not heard the release yet still sends the zero of the
  stop, and its held stick follows.
- `mobility/arm true` is refused while a wheel speed setpoint is above `arm_max_speed`: `swerve_kinematics` keeps
  ramping while disarmed, so arming at once would start the loops at the full setpoint. Stop the command, then arm.
  Without fresh setpoints it is accepted.
- If the setpoints go stale while the feedback is fresh (the kinematics node died), the wheels are held still like on an
  e-stop (state `braking_stale`, `stale_brake`). Not with `remote: true`, and never before the first setpoint came.
- With `remote: true` the enable is dropped for `remote_reset_time` when a brake ends, so the loops elsewhere reset
  their integrators like the local ones do. They keep them when braking starts, since cutting the loops there
  would drop the brake.
- The real rover starts disarmed: `ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"`.
- The e-stop is software only.

## Teleop

Keyboard: `W` `S` drive, `A` `D` steer, `1` to `4` pick ackermann, crab, spot or explicit, `+` `-` change the
speed scale. The window reads real key presses and releases, so two keys can be held at once.
Joystick: hold the dead man button to drive. The button and axis numbers are in `config/teleop.yaml` and are
not confirmed on the real pad.

```bash
ros2 run rover_drive_control teleop_rover --ros-args --params-file <share>/config/teleop.yaml
ros2 run rover_drive_control teleop_rover_gui --ros-args --params-file <share>/config/teleop.yaml
ros2 run joy joy_node --ros-args --params-file <share>/config/teleop.yaml
ros2 run rover_drive_control teleop_joy --ros-args --params-file <share>/config/teleop.yaml
```

### E-stop

The `estop` node owns `mobility/estop` (reliable, transient local). Anyone asks on `mobility/estop_request`:
true stops at once, false releases. A release closer than `holdoff` (0.7 s, `config/mobility.yaml`) to the
previous request is ignored, so a held key or a double click leaves the rover stopped. Only a request
releases it, and the node publishes the state at start, at every change and twice a second, on wall time. It runs on
every target and needs no teleop.

**The rover starts stopped** (`start_stopped`) on every target, also after the `estop` node restarts. A person releases
it with `X`, the RELEASE button, the joystick e-stop button or:

```bash
ros2 topic pub --once /mobility/estop_request std_msgs/msg/Bool "{data: false}"
```

`estop_timeout` (1.5 s) of `swerve_kinematics` and `wheel_controller` here, and of `drive_actuator` in
`rover_actuators`: that long without a `mobility/estop` message counts as an e-stop, so a dead or frozen `estop` node
stops the wheels. The age is wall time, also on simulated time. When the messages return, their state is followed
again. The arm nodes of `rover_actuators` have the same setting in `arm.yaml`.

A `cmd_vel` that stops for `command_timeout` after it has come is warned about on `mobility/diagnostics`
(`mobility/cmd_vel`).

In the teleop, `X`, the STOP button of the window and the joystick e-stop button send a request, the teleop
follows `mobility/estop` and sends zero while it is on. Starting a teleop changes nothing. It is a software stop
over the network. It does not cut motor power and does not replace a stop switch on the rover.

## Settings

`config/mobility.yaml` for every target, `rover_actuators/config/mock.yaml` for the mock, `config/teleop.yaml` for the teleop. Topics are in
`contract.yaml`.
