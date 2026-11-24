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
| `measure_rover.py`, `stability_test.py` | test drives against a running simulation |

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

```bash
colcon test --packages-select rover_gazebo
```

Unit tests for the plain modules, node tests against fake publishers, a shutdown test that runs the node as a
process, and tests of config, worlds and the generated world. They need no simulator.

`stability_test.py` is the simulation test. It needs a running simulation with the rover spawned:

```bash
ros2 run rover_gazebo stability_test.py --suite flat       # flat.sdf
ros2 run rover_gazebo stability_test.py --suite obstacle   # ledge.sdf, bars.sdf
```

Last results on Gazebo Harmonic 8.11 with ROS 2 Jazzy: `ledge` passes, `bars` fails 3 checks, `flat` fails 14,
`suspension:=mimic` fails 60. The flat failures are Ackermann arcs that shake, a suspension residual of 5 to 10
degrees in explicit mode, and wheels that stop responding after leaving `explicit_pid` late in the full suite. See `docs/VERIFICATION.md`
for the measurements and their history.

## Docs

`docs/DESIGN.md` explains the suspension and how the CAD export was fixed. `docs/INTEGRATION.md` covers topics,
frames and driving modes. `docs/VERIFICATION.md` lists what was measured and what was not.
