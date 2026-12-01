# rover_mobility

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
| `wheel_odometry` | body motion from the wheels, for checks and tests |
| `mock_adapter` | motors without a simulator |

Adapters for the simulator and the real rover are in `rover_gazebo` and `rover_mobility_can`.
Start it with `ros2 launch rover_bringup mobility.launch.py`.

## Safety

- Zero effort when disarmed, or when any joint's feedback or the setpoints are old.
- On e-stop the wheels are held still with the motors (`estop_brake`). Without feedback, or disarmed, the effort
  is cut instead.
- With `remote: true` (the loops run elsewhere, as in Unity) the same states apply. `mobility/controller_enable` is true while running
  and while braking, and false in every other state, so the loops elsewhere hold the wheels on the stopped
  setpoints of `swerve_kinematics` during an e-stop and cut the effort when braking is not possible.
- After an e-stop release the rover waits for a zero command or a new command stream.
- The real rover starts disarmed: `ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"`.
- The e-stop is software only.

## Settings

`config/mobility.yaml` for every target, `config/mock.yaml` for the mock. Topics are in
`contract.yaml`.
