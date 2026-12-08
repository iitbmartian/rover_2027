# rover_drive_kinematics

Four-wheel-steer driving maths for the rover's four steering modes, no ROS.

| To change | Look in |
|---|---|
| wanted motion to wheel angles and speeds: ackermann, crab, spot, explicit | `swerve/` (`SwerveSolver`, `SwerveLimits`) |
| body motion fitted to the four wheels | `forward/body_fit.py` |
| wheel and suspension geometry from `rover_description` | `geometry/` |
| angle wrapping and rate limits | `angles/` |

## Run

```bash
rover build rover_drive_kinematics
rover test rover_drive_kinematics
```
