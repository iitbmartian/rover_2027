# A silent topic, service or node

## Order of checks

1. Is the process alive? `ros2 node list`, then the launch output.
2. `ros2 topic info -v /topic`: publisher count and subscription count.
3. A count of zero on one side is a name, namespace, remap or type problem, or that node is down.
4. Both sides present and silent: QoS, or the publisher is waiting (lifecycle inactive, a condition in the code,
   a silent device).
5. `ros2 topic echo` receives while your node stays silent: the node's QoS, executor or callback
   ([timing](timing.md)).

## Names

| Written in code | Resolves to, for node `drive` in namespace `/arm` |
|---|---|
| `state` | `/arm/state` |
| `/state` | `/state` |
| `~/state` | `/arm/drive/state` |

Keep names relative in nodes, so a namespace or remap moves them together.

```bash
ros2 run <pkg> <node> --ros-args -r __ns:=/arm -r __node:=drive -r chatter:=state
```

Remaps are fixed at start. In one process with several nodes, prefix the rule with the node name:
`-r talker:chatter:=state`. Node and namespace renames apply before topic remaps.

Two nodes with the same full name make `ros2 node list` print a warning, and parameter and lifecycle commands
may reach either one.

## QoS

The subscriber requests, the publisher offers. Every policy has to be compatible.

| Publisher | Subscriber | Result |
|---|---|---|
| best effort | reliable | silent |
| reliable | best effort | works |
| volatile | transient local | silent |
| transient local | volatile | new messages only |
| transient local | transient local | late starters get the stored messages |
| deadline or lease longer than requested, or unset when requested | | silent |

An incompatible pair logs a warning on the side that finds it:

```text
New publisher discovered on topic '/chatter', offering incompatible QoS. No messages will be received from it.
Last incompatible policy: DURABILITY
```

`topic info -v` in Jazzy shows history depth as `UNKNOWN` with the default middleware, so read depth from the
code. Choosing profiles is covered in [qos](../../nodes/references/qos.md).

## Types

`ros2 topic list -t` showing two types for one topic means two programs disagree. `topic info -v` prints a type
hash per endpoint: different hashes mean the two were built from different definitions. Rebuild both.

## Services and actions

| Symptom | Check |
|---|---|
| client waits forever for the service | `ros2 service list -t`: exact name and type |
| call sent, no response | server alive and spinning; blocking callback ([timing](timing.md)) |
| goal rejected | the server's goal policy and log |
| action absent | `ros2 action info /name` shows the server count |

## Discovery

When everything above agrees and the nodes still miss each other, compare the environment of both shells:
`ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, `ROS_STATIC_PEERS`, `ROS_LOCALHOST_ONLY`,
`RMW_IMPLEMENTATION`. See [network](network.md).

## Sources

- <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/Node-arguments.html>
- <https://design.ros2.org/articles/topic_and_service_names.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors, and from
design.ros2.org ([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)), by its authors. Changed from the
original. Checked 2026-12-07 for Jazzy.
