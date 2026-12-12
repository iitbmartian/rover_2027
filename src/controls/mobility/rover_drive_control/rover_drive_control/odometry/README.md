# odometry

Body motion and pose from the wheels. Part of [rover_drive_control](../../README.md).

| Node | File | Job |
|---|---|---|
| `wheel_odometry` | `wheel_odometry_node.py` | fits the body motion to the wheels, integrates a pose, publishes it once per feedback message |

| File | Holds |
|---|---|
| `pose_integrator.py` | `Pose` and `PoseIntegrator`, no ROS; a gap over `max_integration_gap` is not integrated |

The least squares fit is `BodyFit` in [rover_drive_kinematics](../../../rover_drive_kinematics/README.md).

| Topic | Direction | Type |
|---|---|---|
| `mobility/wheel_feedback` | in | `rover_msgs/WheelFeedback` |
| `mobility/wheel_odom` | out | `nav_msgs/Odometry`, `odom` to `base_footprint` |
| `tf` | out, `publish_tf: true` only | `tf2_msgs/TFMessage` |

Parameters: `configs/mobility/nodes/odometry.yaml`, `publish_tf: true` in `targets/real_drive.yaml`
([parameters](../../../../../../docs/mobility/parameters.md#odometryyaml-wheel_odometry)).

Test: `src/tests/unit/controls/mobility/rover_drive_control/test_odometry_and_model.py`.
