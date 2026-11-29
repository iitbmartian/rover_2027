---
name: ros2-structure
description: Decide how ROS 2 code in rover_2027 is organised, meaning which package and group something belongs in, how files are laid out, what goes in which node, when to use a topic, service or action, how nodes, topics, frames and QoS are named and chosen, how parameters and config files are managed, and how launch files are arranged. Use this before writing or porting any package, node, launch file or config file, and whenever the user asks where something should go, whether to split or merge nodes or packages, or how to handle parameters, even if they only say "add a node for X".
---

# ros2-structure

Use this to decide the shape before writing code. `design-review` judges existing code against the rules,
this says how to build it in the first place.

| Question | Read |
|---|---|
| Which group, package, folder or file? | `references/layout.md` |
| One node or several, topic or service or action, names, QoS, frames, launch? | `references/nodes.md` |
| Where does a value live, how is it declared, checked and overridden? | `references/parameters.md` |

## Steps

1. **List what the work does** as jobs: read a device, compute, decide, command, report. One line each.
2. **Place each job**: group and package (`layout.md`), then node or plain library (`nodes.md`).
3. **Write the interfaces first**: topics, services, actions, frames and QoS in `contract.yaml`. A new message
   goes through the `new-interface` skill.
4. **Write the parameters**: names, units, defaults, limits and which file sets them (`parameters.md`).
5. **Then code**: logic with no `rclpy`, a thin node around it, a launch file, the tests in
   `src/tests/rover_tests/<package>_tests/`.
6. Check with `python3 .claude/tools/dep_lint.py`, `contract_check.py` and `test_check.py`.

Ask before: a new package or group, moving a package between groups, a change to `rover_msgs`, or a rule
here that does not fit the case. Everything else, follow the rule and move on.
