# rover_drive_kinematics

Four wheel steer driving maths, with no ROS. `SwerveSolver` turns a wanted body motion into wheel angles and speeds
for the four modes it solves: `ackermann`, `crab`, `spot` and `explicit` (`MODES` in `swerve/swerve_limits.py`).
`rover_drive_control` runs it in its `swerve_kinematics` node, and `rover_ekf` reads its wheel geometry. The modes an
operator is offered, their order and what each axis means in them are set in `configs/mobility/nodes/steering.yaml`,
not here.

| To change | Look in |
|---|---|
| wanted motion to wheel angles and speeds | `swerve/` (`SwerveSolver`, `SwerveInverse`, `SwerveLimits`, `SteerFold`) |
| body motion fitted to the four wheels | `forward/body_fit.py` |
| wheel and suspension geometry from `rover_description` | `geometry/` (`GeometryLoader`, `RoverGeometry`) |
| angle wrapping (rate limits `Ramp` and `SlewLimiter` are in `rover_node_kit` `values/`) | `angles/` |

Wheel order is FL, FR, BL, BR, angles are positive to the left and speeds positive forward. Speed, yaw, spin and turn
radius limits come from `configs/mobility/limits.yaml`, the wheel geometry from
`rover_description/config/rover_kinematics.yaml`.

## Run

```python
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_solver import SwerveSolver

solver = SwerveSolver(GeometryLoader.load(GeometryLoader.default_path()))
angles, speeds = solver.step((0.5, 0.0, 0.0), 0.02)    # vx, vy, omega; the step in s
```

```bash
rover build rover_drive_kinematics
rover test rover_drive_kinematics
```

How the solver is used and which way a wheel turns: [docs/mobility/steering](../../../../docs/mobility/steering.md).

## Test

Suites: `src/tests/unit/controls/mobility/rover_drive_kinematics` (`test_swerve.py` for the modes and limits,
`test_parts.py` for angles, geometry and the body fit).
