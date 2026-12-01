# rover_gazebo

The rover in Gazebo: worlds, bridge and controller settings, the drive stack's adapter and
the suspension node. Driving itself is `rover_mobility`.

| Node | Does |
|---|---|
| `rocker_coupling_node.py` | holds the rockers with joint torques |
| `gt_odom_tf.py` | ground truth odometry as the `odom` transform, for debugging SLAM |
| `gazebo_adapter.py` | the drive stack's adapter: joint feedback in, motor model torques out |

The suspension law is in `suspension.py`, which does not import ROS.

## Run

```bash
./rover build
./rover sim                # flat ground, or: ./rover sim ledge, bars, marsyard, empty_world
```

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). Suspension parameters are in `config/rover_control.yaml`, the
controllers in `config/controllers.yaml`, the drive
stack's settings in `config/gazebo_mobility.yaml`, the bridged sensors in `config/bridge.yaml`.

`docs/DESIGN.md` explains the suspension and the fixes to the CAD export, `docs/INTEGRATION.md` the topics,
frames and driving modes.
