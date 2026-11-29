# rover_kinematics

Four-wheel-steer driving maths for the rover's five steering modes, no ROS.

| Module | Use |
|---|---|
| `drive.DriveSolver` | wanted motion to four steering angles and wheel speeds, five modes |
| `drive.Limits` | the speed, angle and ramp limits |
| `geometry.load_geometry` | wheel and suspension geometry from `rover_description` |

## Run

```bash
./rover build rover_kinematics
./rover test rover_kinematics
```
