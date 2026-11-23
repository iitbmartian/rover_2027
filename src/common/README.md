# common

Small shared libraries with no ROS nodes, so any package can use them.

| Package | Scope |
|---|---|
| `rover_can_ids` | CAN arbitration ids, one source of truth |
| `rover_frames` | frame and topic name constants |

Create a package with `python3 tools/new_package.py common <name>`. Placeholder directories below
contain a README and a `COLCON_IGNORE`, which `new_package.py` removes.
