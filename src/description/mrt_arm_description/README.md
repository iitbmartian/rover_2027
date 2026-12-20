# mrt_arm_description

The model of the arm, made from `new_arm_assem_1.STEP`. The IK reads the same URDF, so the shape of the arm has one
source. Lengths are in metres, angles in radians, masses in kilograms.

| Path | Content |
|---|---|
| `urdf/mrt_arm.urdf` | the whole model without xacro, read by the IK and the launch file |
| `urdf/mrt_arm.urdf.xacro`, `mrt_arm_gazebo.xacro` | the source of the same model, and its Gazebo part |
| `meshes/visual`, `meshes/collision` | STL files, in Git LFS |
| `launch/arm_description.launch.py` | the model and its transforms, moved by `arm/joint_states` |

The Gazebo part names `config/mrt_arm_controllers.yaml`, which comes with the Gazebo adapter of the arm
([plan](../../../docs/porting/rover_arm.md)). Until then this model has no controllers in Gazebo.

## Joints

| Joint | Type | Limits | Moves |
|---|---|---|---|
| `linear_base_joint` | slides along x | -0.22 to 0.18 m | the whole arm on its rail |
| `shoulder_pitch_joint` | turns about x | -1.5708 to 1.5708 rad | the upper arm, straight up at 0 |
| `elbow_pitch_joint` | turns about x | -2.0 to 2.0 rad | the forearm, in line with the upper arm at -1.7657 |
| `wrist_pitch_joint`, `wrist_roll_joint` | turn | 1.5708 rad either way, none | the gripper |
| `wrist_left_worm_joint`, `wrist_right_worm_joint` | turn | none | the worms of the wrist |
| `gripper_joint` | slides along x | -0.09 to 0.02 m | the moving jaw |

`tool_link` is the point between the fingertips. It lies on the roll axis of the wrist, so a roll does not move it.

The limits of the elbow may be wrong. The ones the controls use are in
[configs/joints/arm/arm.yaml](../../../configs/joints/arm/arm.yaml); change both after measuring.

## Run

```bash
ros2 launch mrt_arm_description arm_description.launch.py
```

The frames start with `arm/`, because the rover model has a `base_link` too.

## Test

`src/tests/unit/description/mrt_arm_description`: the URDF equals its xacro, the link tree is sound, every mesh is
there, and the joints match `configs/joints/arm/arm.yaml`.
`src/tests/ros2/description/mrt_arm_description`: the launch file publishes every frame with its prefix.
