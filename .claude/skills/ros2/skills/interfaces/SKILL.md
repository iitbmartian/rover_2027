---
name: interfaces
description: >-
  Creates and changes rover_msgs messages, services and actions. Use for any new or changed .msg, .srv or
  .action, or "we need a topic for X".
---

# ROS 2 interfaces

All custom messages, services and actions live in `src/interfaces/rover_msgs/`. It is a shared area: every other
package depends on it. Show the proposed definitions and get approval before writing them, and say in the pull
request that `src/interfaces` changed.

Choosing between a topic, service, action or parameter belongs to [ros2:design](../design/SKILL.md).
Field syntax, arrays, constants and naming are in [references/types.md](references/types.md).

## Choose the type

Use the standard ROS type when its meaning fits: tools such as Nav2 and RViz depend on it. Look first in `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`,
`diagnostic_msgs`, `std_srvs`, `builtin_interfaces` and the action packages already in the workspace.

```bash
ros2 interface list
ros2 interface show sensor_msgs/msg/BatteryState
```

It fits when every field you need has the same meaning and unit there. Otherwise define a clear custom message in
`rover_msgs` that groups the data. Each value gets its own named field: a loose array such as `Float32MultiArray`,
or a field reused for a second meaning, leaves every reader guessing.

## Rules

| Rule | Detail |
|---|---|
| A message in use only grows | add fields at the end; keep the order, type, name and default of existing ones |
| Breaking change | a new message name; remove the old one and every use of it in the same change, with no deprecated copy |
| Unused message | delete it with its tests and README row; `message_check` fails while any code still names it |
| New meaning | a new field name; a reused name still compiles and misleads every reader |
| Names | one interface per file, CamelCase noun; fields snake_case; constants UPPER_CASE |
| Families | a shared prefix, such as `Arm*` |
| Header comment | what it is for and who publishes or serves it |
| Physical fields | unit and sign in a trailing comment: `# rad, positive counterclockwise` |
| Header field | `std_msgs/Header header` on state and telemetry, and on commands where staleness matters |
| Width | separate command, state and diagnostics; split above about 15 fields; fields that always travel together share one message |
| Repeated variants | one message with a named id, or an array of a message that groups one item's fields |

Changing an existing interface before its first release still needs approval. Merging two messages changes
meaning, so ask.

## Steps

1. Find who will publish, serve and read it: search the code for the type name and the topic name.
2. Draft the file text and the list of users. When code imports a type that no file defines, collect every use
   before proposing fields.
3. Get approval.
4. Add the file under `msg/`, `srv/` or `action/`. A new dependency type also needs `find_package`,
   `DEPENDENCIES` in `rosidl_generate_interfaces` and a `<depend>` in `package.xml`.
5. Lint, build and test (below).
6. Update every user and its `contract.yaml`. Pass floats from Python as `0.0`.
7. Add or extend the test that pins the field names and types, in `src/tests/unit/interfaces/rover_msgs/`, so an
   accidental change fails CI ([test:write](../../../test/skills/write/SKILL.md)).

## Check

[Commands on Windows](../../../repo/skills/start/references/windows.md).

```bash
python3 .claude/skills/ros2/skills/interfaces/scripts/lint_msgs.py src/interfaces
rover build rover_msgs
source install/setup.bash && ros2 interface show rover_msgs/msg/<Name>
rover test rover_msgs
rover check
```

Fix every lint error and read every warning.
