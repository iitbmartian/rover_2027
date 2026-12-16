---
name: nodes
description: >-
  Writes ROS 2 Python or C++ nodes and launch files, parameters, lifecycle, QoS and executors. Use to create or
  change a node or move logic out of it.
---

# Write ROS 2 nodes

A new node or interface is designed first with [ros2:design](../design/SKILL.md) inside
[plan:work](../../../plan/skills/work/SKILL.md). The person confirms the language there: Python by default, C++
where timing matters a lot.

## Every node is a class

Publisher, subscriber, service, action server, lifecycle node and component: each is a class derived from the
framework's node class. Its rules live in classes that it builds or receives, and a launch file's logic lives in a
launch class. `main` and `generate_launch_description` are
[shells](../../../code/skills/principles/references/oop.md#shells) that create an object and call it.

## The line

The thin node rule, and what goes in the node or in plain classes, is in
[docs/structure/nodes.md](../../../../../docs/structure/nodes.md#what-goes-where).
[code:structure](../../../code/skills/structure/SKILL.md) owns folders, and
[code:principles](../../../code/skills/principles/SKILL.md) owns object-oriented design and method shape.

## Feature folder

A node and the plain modules it imports share a folder named for the feature. File names say what each file does.

```text
my_robot/arm_control/
  arm_controller_node.py   parameters, topics, services, timers
  diagnostics.py           loop status to DiagnosticArray (ROS helper, beside the node)
  loops/   pid.py  loop_clock.py            plain
  safety/  brake_latch.py  drive_state.py   plain
```

ROS files sit beside a node. A sub-folder that has no node holds plain code only. C++ draws the same line with a
logic library ([cpp-node](references/cpp-node.md)). Search for a shared helper before writing one
([Reuse](../../../code/skills/principles/SKILL.md#reuse)).

## Writing a node

Write the test first: `unit` for the plain classes, `ros` and `rostest` for the node and launch file
([test:write](../../../test/skills/write/SKILL.md)). A test double stays under `src/tests/`.

Read the references for the job in hand.

| Job | Reference |
|---|---|
| Python node, settings, action server | [python-node](references/python-node.md) |
| C++ node, logic library, CMake | [cpp-node](references/cpp-node.md) |
| launch files | [launch](references/launch.md) |
| parameters and YAML | [parameters](references/parameters.md) |
| topic, service and action names, QoS values | [names](references/names.md) |
| lifecycle nodes, containers | [lifecycle-composition](references/lifecycle-composition.md) |
| QoS | [qos](references/qos.md) |
| executors, callback groups, calls from callbacks | [executors](references/executors.md) |

The team's rules for names, QoS, ownership and launch are in
[docs/structure/nodes.md](../../../../../docs/structure/nodes.md), and for parameters in
[parameters.md](../../../../../docs/structure/parameters.md).

Before logic leaves an existing node, record its behaviour ([code:characterize](../../../code/skills/characterize/SKILL.md)).

## Safety on exit and silence

- A node that moves hardware commands the safe state when its input goes quiet, judged on its own clock.
- It commands the safe state again on exit, for both SIGINT and SIGTERM. The default signal handlers of `rclpy`
  close the context before your code runs, so publishing then fails. The node references show the working shape.
- A crash, `SIGKILL` or power loss skips the exit code. The receiver below (board, driver) needs its own timeout:
  check that it has one.
- Read and check every parameter at start, before anything can move. Values follow
  [one rule](../../../../../docs/structure/parameters.md#one-rule).
- Expose each value as a parameter that can change while the node runs, live or restart, checked before it is set:
  [live parameters](../../../../../docs/structure/live-parameters.md#live-parameters). A hardware or library package holds
  no name or tuning number itself: [generic package](../../../../../docs/structure/live-parameters.md#generic-package).

## Check

1. Nodes, drivers and launch logic are classes, and each required function only creates and calls.
   Each callback converts, calls and publishes; the rules are in plain modules with `unit` tests
   ([test:write](../../../test/skills/write/SKILL.md)).
2. In simulation or with a fake, stop the node with Ctrl-C and with `kill`, and read the safe command on the output
   topic.
3. `ros2 topic info -v <topic>` shows compatible QoS on both ends.
4. Every YAML key matches a declared parameter: ROS ignores a misspelt one silently. Started with its config
   file left out, the node stops and names the parameter and the file.
5. Run the shape check:

```bash
python3 .claude/skills/code/skills/structure/scripts/shape_check.py
```

A fault in the running system goes to [ros2:debug](../debug/SKILL.md).
