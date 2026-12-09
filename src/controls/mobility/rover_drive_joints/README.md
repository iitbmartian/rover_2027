# rover_drive_joints

The vocabulary of the drive: the eight joint names and the codecs of the two messages that carry the wheels' state. It
is a Python library. The packages that publish or read the topics run the nodes and list the topics in their
`contract.yaml`. It sits in `controls/mobility`, a package every group may depend on (`dep_lint.py`), because the drive stack, the
real adapter, the simulators and the tests all name the same joints.

The eight joints are `fl_steer`, `fr_steer`, `bl_steer`, `br_steer`, then `fl_drive` to `br_drive`, each group in the
wheel order of `rover_node_kit`. Steering joints are angles in rad, drive joints are wheel speeds in rad/s.

| To change | Look in |
|---|---|
| the joint names, their groups and order | `rover_drive_joints/joint_names.py` (`STEER_JOINTS`, `DRIVE_JOINTS`, `JOINTS`) |
| how `rover_msgs/WheelFeedback` is built and read | `messages/wheel_feedback_msg.py` (`WheelFeedbackMsg`) |
| how `sensor_msgs/JointState` is built and read | `messages/joint_state_msg.py` (`JointStateMsg`) |
| subscribing the feedback as `wheel_feedback` or as its `joint_states` mirror | `messages/feedback_subscription.py` (`FeedbackSubscription`) |

Reading keeps only finite values within `RoverValues.plausible_limits()` of `rover_node_kit`. A node therefore sees a
missing joint, never a NaN position.

## Used by

| Package | Uses |
|---|---|
| `rover_drive_control` | joint names and `FeedbackSubscription` in the five drive nodes and `mobility_health` |
| `rover_drive_adapter` | joint names and both codecs in `EffortIntake` and `FeedbackNode` |
| `rover_gazebo`, `rover_unity`, `rover_fakes` | joint names and `JointStateMsg` in their adapters and fakes |

## Run

```python
from rover_drive_joints.joint_names import DRIVE_JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg

msg = JointStateMsg.make(stamp, DRIVE_JOINTS, velocity=[1.0, 1.0, 1.0, 1.0])
positions, velocities, efforts = JointStateMsg.to_dicts(msg)
```

```bash
rover build rover_drive_joints
rover test rover_drive_joints
```

## Test

Suite: `src/tests/unit/controls/mobility/rover_drive_joints` (`test_feedback_codecs.py`: joint order, values
that are NaN, a list of the wrong length, a module flagged invalid).

## History

The joint names and the message codecs were `joints/` and `messages/` of `rover_drive_adapter`. That package keeps one
line re-export files at the old paths until step 2W of
[the mobility plan](../../../docs/plans/2026-12-09-mobility-structure.md). New code imports from this package.
