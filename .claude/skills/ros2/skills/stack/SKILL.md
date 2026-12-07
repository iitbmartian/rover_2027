---
name: stack
description: >-
  Robot stack: TF, URDF, xacro, ros2_control, Gazebo, Nav2, SLAM, robot_localization. Use for transforms, the
  robot model, controllers, sim, navigation or mapping.
---

# The ROS 2 robot stack

## Which reference

Read the one or two that match the task.

| Task | Reference |
|---|---|
| frames, static and moving transforms, lookup errors | [references/frames-tf.md](references/frames-tf.md) |
| robot model, meshes, inertia, xacro macros | [references/urdf-xacro.md](references/urdf-xacro.md) |
| controller manager, controllers, hardware components | [references/ros2-control.md](references/ros2-control.md) |
| worlds, spawning, topic bridge, simulation time | [references/gazebo.md](references/gazebo.md) |
| navigation servers, costmaps, planners, goals that fail | [references/nav2.md](references/nav2.md) |
| RTAB-Map, slam_toolbox, EKF, GPS | [references/slam-localization.md](references/slam-localization.md) |

The project's own frame, topic and controller names come from its URDF, launch files, YAML and
[docs/structure](../../../../../docs/structure/README.md). Read them before applying an example name.

## Frame and owner map

Each transform has exactly one publisher. Write this map for the system in hand before changing a source of TF.

| Transform | Usual owner |
|---|---|
| `map` to `odom` | SLAM or global localization |
| `odom` to `base_link` | one odometry source: EKF, drive controller or visual odometry |
| `base_link` to fixed parts | `robot_state_publisher`, from the URDF |
| `base_link` to moving parts | `robot_state_publisher`, from `joint_states` |

Before adding a node that can publish TF, set `publish_tf` or its equivalent so that the map stays one to one.

## Work order for a fault

Check from the bottom up, because each layer reads the one above it in this list.

1. Clock: all nodes agree on `use_sim_time`, and `/clock` arrives in simulation.
2. TF tree: one connected tree, one owner per transform.
3. Sensor and odometry data: rate, `frame_id`, stamp, signs.
4. State estimate, then map and localization.
5. Costmaps, planner, controller.

[ros2:debug](../debug/SKILL.md) covers graph, QoS and discovery faults.

## Safety

A launch of controllers or navigation against a real base can move it. A person powers and moves real hardware, so
prove a change in simulation or with a mock hardware component first.

## Check

- Each transform in the tree has one owner.
- Names in YAML match the node and plugin names at run time (`ros2 param dump`).
- Every command in the answer was run, or is marked unverified.
- [test:write](../../../test/skills/write/SKILL.md) covers the test layer for the change.
