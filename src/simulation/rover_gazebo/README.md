# rover_gazebo

The rover in Gazebo: worlds, bridge and controller settings and
the suspension controller. The drive stack's adapter, `gazebo_adapter`, is in `rover_actuators`. Driving itself is `rover_drive_control`.

| Node | Does |
|---|---|
| `gt_odom_tf.py` | ground truth odometry as the `odom` transform, for debugging SLAM |

The suspension is held by `RockerHoldController` (C++), which runs inside the simulator's control loop,
so its torques have no topic delay. Its law is in `include/rover_gazebo/rocker_coupler.hpp`, which does not import ROS.

The driven joints take torques through `TimedEffortController` (C++). A plain forward controller applies the last
command for ever, so this one commands zero torque once none has arrived for `command_timeout` seconds of simulated
time (`config/controllers.yaml`), as when the adapter or the clock bridge died.

## Run

```bash
rover build
# the rover starts stopped: press RELEASE in the teleop window before driving
rover sim                # flat ground, or: rover sim ledge, bars, marsyard, empty_world
```

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). The suspension and
controller settings are in `config/controllers.yaml`, the drive
stack's settings in `rover_actuators/config/gazebo_mobility.yaml`, the bridged sensors in `config/bridge.yaml`.

`docs/DESIGN.md` explains the suspension and the fixes to the CAD export, `docs/INTEGRATION.md` the topics,
frames and driving modes.
