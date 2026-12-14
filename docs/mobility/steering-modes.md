# Steering modes

`swerve_kinematics` solves four modes. The list offered to operators, its order and the meaning of each axis are set in
`configs/mobility/nodes/steering.yaml` (`modes`, `mode_map`) and nowhere else. A front end learns them from the latched topic
`mobility/steer_modes` and asks for one through `mobility/set_steer_mode`.

![set_steer_mode moves the node between ackermann, crab, spot and explicit](diagrams/steering-modes.svg)

*The four modes. The parameter `mode` (ackermann) is the mode at start.*

| Mode | `linear.x` | `linear.y` | `angular.z` | Solved by |
|---|---|---|---|---|
| `ackermann` | `speed` | `none` | `yaw` | body yaw rate, capped so the turn radius stays at or above `min_turn_radius` (0.8 m) |
| `crab` | `speed` | `speed` | `none` | all wheels point along the velocity (vx, vy); its length is clamped to `max_speed` |
| `spot` | `none` | `none` | `spin` | spin in place, up to `max_spin_rate` (0.7854 rad/s) |
| `explicit` | `speed` | `none` | `aim` | one shared steering angle for all wheels, moved by the steering rate |

In `explicit` mode `angular.z` of `cmd_vel` is ignored and `mobility/steer_rate_cmd` (rad/s, left positive) sets the rate of the
shared angle, limited by `explicit_max_steer_rate` (1.0 rad/s) and `explicit_max_steer_angle` (1.5708 rad). The shared angle is
published on `mobility/steer_aim` at 100 Hz in this mode only; the other modes publish nothing there. On entering explicit mode the wheels sweep to straight from the angle of the front left
wheel, and any steering rate command ends the sweep.

## Limits applied in every mode

| Limit | Value | Parameter, file |
|---|---|---|
| Speed | 0.6 m/s | `max_speed`, `limits.yaml` |
| Yaw rate, ackermann and crab | 1.0 rad/s | `max_yaw_rate`, `limits.yaml` |
| Steering range | 1.5708 rad | `steer_limit`, `limits.yaml` |
| Steering setpoint speed | 1.0 rad/s | `max_wheel_turn_rate`, `steering.yaml` |
| Standstill to full speed | 1.2 s | `speed_ramp_time`, `steering.yaml` |
| Lock to lock yaw | 0.8 s | `steer_ramp_time`, `steering.yaml` |
| A wheel slower than this holds its angle | 0.001 m/s | `hold_epsilon`, `steering.yaml` |

A target file may lower a limit of `limits.yaml` but not raise it; `mobility.launch.py` refuses otherwise.

## The mode service

![A request is refused for an unknown name, answered at once for the mode in use, or sets the mode and publishes it](diagrams/steer-mode-service.svg)

*What `mobility/set_steer_mode` does with a request.*

```bash
ros2 service call /mobility/set_steer_mode rover_msgs/srv/SetSteerMode "{mode: crab}"
ros2 topic echo /mobility/steer_mode --once
```

| Request | Reply | Mode after |
|---|---|---|
| a listed name, in any case, with spaces around | `success: true`, `steer mode crab` | the new mode, published on `mobility/steer_mode` |
| the mode in use | `success: true`, `steer mode already crab` | unchanged |
| an unknown name | `success: false`, `unknown steer mode 'x', expected one of (...)` | unchanged |

A change resets the ramped command, so an axis the old mode ignored does not leak into the new one.

## Adding or reordering a mode

1. A new solver mode is a code change in `rover_drive_kinematics/swerve` (`MODES` in `swerve_limits.py`).
2. Listing or ordering a mode, and the role of each axis, is a change of `modes` and `mode_map` in `steering.yaml`. The node refuses
   a name that is not a solver mode, a mode listed twice, a role list that does not hold three roles, and an unknown role.
3. Operators need no change: the teleop reads `mobility/steer_modes`.
