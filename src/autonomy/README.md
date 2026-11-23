# autonomy

Navigation, SLAM, state estimation, strategy and perception.

| Package | Scope |
|---|---|
| `rover_nav2` | Nav2 configuration, planners and controllers, 3D navigation |
| `rover_slam` | RTAB-Map and related mapping |
| `rover_ekf` | sensor fusion |
| `rover_strategy` | exploration, task allocation, recovery |
| `rover_perception` | object detection, classification, AR tags |

Create a package with `python3 tools/new_package.py autonomy <name>`. Placeholder directories below
contain a README and a `COLCON_IGNORE`, which `new_package.py` removes.
