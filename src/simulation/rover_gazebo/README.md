# rover_gazebo

The rover in Gazebo: worlds, bridge and controller settings, and the nodes that drive it.

| Node | Does |
|---|---|
| `rover_kinematics_node.py` | `cmd_vel` and steering mode to steering angles and wheel speeds |
| `rocker_coupling_node.py` | holds the rockers with joint torques |
| `control_node.py` | per joint PID in `explicit_pid` mode |
| `gt_odom_tf.py` | ground truth odometry as the `odom` transform, for debugging SLAM |
| `gazebo_adapter.py` | the drive stack's adapter: joint feedback in, motor model torques out |

The driving maths is in `rover_kinematics`, the control laws in `suspension.py`, `pid.py` and
`explicit_pid.py`, none of which import ROS.

## Run

```bash
./rover build
./rover sim                # flat ground, or: ./rover sim ledge, bars, marsyard, empty_world
```

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). Parameters are in `config/rover_control.yaml`, the
controllers in `config/controllers.yaml`, the drive
stack's settings in `config/gazebo_mobility.yaml`, the bridged sensors in `config/bridge.yaml`.

`docs/DESIGN.md` explains the suspension and the fixes to the CAD export, `docs/INTEGRATION.md` the topics,
frames and driving modes.
