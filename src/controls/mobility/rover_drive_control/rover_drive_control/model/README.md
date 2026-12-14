# model

`joint_states` under the names and signs of the robot model. Part of [rover_drive_control](../../README.md).

| Node | File | Job |
|---|---|---|
| `model_joints` | `model_joints_node.py` | publishes every moving joint of the model once per drive joint message |

| File | Holds |
|---|---|
| `model_joint_map.py` | the latest value of every model joint, with the signs of the geometry file, no ROS |

| Topic | Direction | Type |
|---|---|---|
| `mobility/joint_states` | in | `sensor_msgs/JointState` |
| `mobility/suspension_states` | in | `sensor_msgs/JointState` |
| `joint_states` | out | `sensor_msgs/JointState` |

Parameters: `config/model.yaml` of the package ([parameters](../../../../../../docs/mobility/parameters.md#modelyaml-estopyaml-names)).
Without a suspension report the joints stay at `suspension_rest`.

Test: `src/tests/unit/controls/mobility/rover_drive_control/test_odometry_and_model.py`.
