# rover_drive_kinematics

Four-wheel-steer driving maths for the rover's four steering modes, no ROS.

| Module | Use |
|---|---|
| `swerve.SwerveSolver`, `swerve.SwerveLimits` | wanted motion to wheel angles and speeds: ackermann, crab, spot, explicit |
| `swerve.body_twist_from_wheels` | body motion fitted to the four wheels |
| `geometry.load_geometry` | wheel and suspension geometry from `rover_description` |

## Run

```bash
rover build rover_drive_kinematics
rover test rover_drive_kinematics
```
