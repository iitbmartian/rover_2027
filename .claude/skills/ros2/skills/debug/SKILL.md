---
name: debug
description: >-
  Finds faults in a running ROS 2 system. Use for "it does not work", no data, missing node, QoS, parameters
  ignored, launch failure, TF or time errors, a crash or log.
---

# Debugging a ROS 2 system

## Safety

**Publishing to a command topic, calling a service, sending a goal, setting a parameter or changing a lifecycle
state can move the rover.** Work read-only until a person approves the exact command. A person flashes, powers
and moves real hardware.

Reading is free: `list`, `info`, `echo`, `hz`, `get`, `dump`, `show`, `doctor` and the logs.

## Observe

1. Write down the symptom in one line: what was expected, what happens, since when.
2. Get the exact error text and the first error in the log. Later errors often follow from it.
3. Save the graph. Source ROS and the workspace first.

   ```bash
   bash .claude/skills/ros2/skills/debug/scripts/graph_snapshot.sh
   ```

4. Compare it with what should be there: the package's `contract.yaml` and the launch file.

A just-started `ros2` daemon can list a partial graph. Repeat the command, or use
`--no-daemon --spin-time 5`.

## Symptom table

| Symptom | First check | Reference |
|---|---|---|
| topic exists, subscriber stays silent | `ros2 topic info -v <topic>`: counts and QoS on both sides | [no-data](references/no-data.md) |
| node or topic missing | process alive, exact name and namespace | [no-data](references/no-data.md) |
| works on one machine only | domain id, discovery range, multicast | [network](references/network.md) |
| node exits at start, `launch` fails | first error line, sourced workspace | [start-crash](references/start-crash.md) |
| parameter value ignored | `ros2 param get`; node name key in the YAML | [start-crash](references/start-crash.md) |
| crash or segfault | backtrace | [start-crash](references/start-crash.md) |
| node alive but stops reacting | blocking call inside a callback | [timing](references/timing.md) |
| timers silent, time is zero | `use_sim_time` set while `/clock` is silent | [timing](references/timing.md) |
| transform errors | `ros2 run tf2_ros tf2_echo <from> <to>` | [timing](references/timing.md), [frames](../stack/references/frames-tf.md) |
| build or test fails | the package log under `log/latest_build/` | [colcon](../test/references/colcon.md) |
| CAN or device silent | interface up, driver state | [ros2:hardware](../hardware/SKILL.md) |

Commands are listed in [references/cli.md](references/cli.md).

## Prove the cause

1. State one hypothesis and the observation that would disprove it.
2. Check it with a read-only command first.
3. Narrow the system: one node with `ros2 run`, a recorded bag as input ([rosbag](../test/references/rosbag.md)),
   or the simulator.
4. Change one thing at a time.
5. The cause is proven when you can make the fault appear and disappear.

When the evidence stays open, report it as open with what was ruled out.

## Hand over

Report the symptom, the cause, the proof (commands and output) and a proposed fix. Fixing with a regression test
follows [bug:fix](../../../bug/skills/fix/SKILL.md). Searching for further faults follows
[bug:hunt](../../../bug/skills/hunt/SKILL.md), whose
[failure modes](../../../bug/skills/hunt/references/failure-modes.md) are good hypotheses.
