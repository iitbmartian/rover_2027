# rover_gazebo

Gazebo simulation of the rover: worlds, sensor bridge, ros2_control configuration, driving kinematics and the
nodes that run them. The robot model is in `rover_description`.

## Nodes

| Executable | |
|---|---|
| `rover_kinematics_node.py` | `cmd_vel` and steering mode to steering angles and wheel speeds |
| `rocker_coupling_node.py` | holds the four rockers on their kinematic constraints with joint torques |
| `rocker_hold_node.py` | holds the front-left rocker, used with `suspension:=mimic` |
| `control_node.py` | per-joint PID for `explicit_pid` mode |
| `teleop_rover.py`, `teleop_rover_gui.py` | keyboard driving in a terminal or a window |

Topics are listed in [`contract.yaml`](contract.yaml). The nodes need `/clock` (`use_sim_time: true` in
`config/rover_control.yaml`), which the sensor bridge provides in Gazebo.

The maths lives in plain modules without ROS imports (`kinematics`, `suspension`, `explicit_pid`, `pid`, `limits`).
The nodes read parameters and publish.

## Steering modes

| Key | Mode | `linear.x` | `linear.y` | `angular.z` |
|---|---|---|---|---|
| 1 | `ackermann` | forward speed | ignored | yaw rate, limited by the minimum turn radius |
| 2 | `crab` | forward speed | sideways speed | ignored |
| 3 | `spot` | ignored | ignored | spin rate |
| 4 | `explicit` | wheel speed | ignored | steering sweep rate |
| 5 | `explicit_pid` | as `explicit` | ignored | as `explicit` |

Teleop keys: W S drive, A D turn, C straighten the wheels (explicit modes), Space stops, Shift boosts.

A `cmd_vel` with a NaN or infinite value is treated as a stop. Joint states that are not finite are ignored. The
kinematics node sends zero wheel speeds when it exits. The torque nodes keep their last torque on exit.

## Worlds

`empty_world` (default, a walled box), `flat`, `ledge`, `bars`, and `marsyard`. The marsyard world and its texture
are generated during the build by `tools/make_marsyard.py`, they are not in git.

## Sensors

`/imu/data` 100 Hz, `/lidar/points` and `/lidar/scan` 5 Hz, `/camera/image_raw`, `/camera/depth_image`,
`/camera/points`, `/camera/camera_info` 15 Hz, ground-truth `/odom` and `/clock`. Bridge map in `config/bridge.yaml`.

## Tests

The tests live in `src/tests/rover_tests/rover_gazebo_tests`: unit tests of the plain modules, node tests against
fake publishers, a launch test that starts the real nodes and checks how they exit, and tests of the config,
the worlds and the contract. None needs a simulator.

```bash
colcon test --packages-select rover_tests
```

The simulator stability suite is in `rover_tests` as well, see its README. Last results on Gazebo Harmonic 8.11
with ROS 2 Jazzy: `ledge` passes, `bars` fails 3 checks, `flat` fails 14, `suspension:=mimic` fails 60. The flat
failures are Ackermann arcs that shake, a suspension residual of 5 to 10 degrees in explicit mode, and wheels that
stop responding after leaving `explicit_pid` late in the full suite. The measurements and their history are in
`src/tests/rover_tests/docs/rover_gazebo_verification.md`.

## Docs

`docs/DESIGN.md` explains the suspension and how the CAD export was fixed. `docs/INTEGRATION.md` covers topics,
frames and driving modes. `src/tests/rover_tests/docs/rover_gazebo_verification.md` lists what was measured and what was not.
