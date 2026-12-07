# Decisions and edge cases

## Topic, service, action, parameter

| | Topic | Service | Action |
|---|---|---|---|
| direction | one way, any number of publishers and subscribers | request and reply | goal, feedback, result |
| result | none | one response | result with a final status |
| cancel | none | none | supported |
| fits | continuous data and state | short tasks that finish at once | long tasks |

| Case | Choose | Reason |
|---|---|---|
| velocity or joint command stream | topic | newest value wins; the receiver's timeout covers a dead sender |
| arm, disarm, reset | service | the caller needs yes or no with a reason |
| "move to pose", "dock", "calibrate" | action | takes time and may be cancelled |
| request that may take 0.1 s or 10 s | action | a service caller has no way to cancel |
| mode that several nodes follow | service to change it, latched topic to announce it | late starters read the current mode |
| gain or limit | parameter | tuned by a person, kept in YAML |
| value one node changes on another every cycle | topic | parameters are settings, and a set is a service call |
| emergency stop | topic, repeated, plus a receiver timeout | every actuator node hears it without a request |

## Actions: goal policy and endings

The server decides what happens when a second goal arrives while one runs. State one policy:

| Policy | Behaviour | Fits |
|---|---|---|
| reject | refuse the new goal while busy | calibration, anything unsafe to interrupt |
| replace | abort the running goal, start the new one | motion targets |
| queue | accept and run in order | job lists; say how long the queue may grow |

A goal ends succeeded, aborted (the server gave up) or canceled (the client asked). Say what the robot does in
each, and when the server accepts a cancel. A working server is in
[python-node](../../nodes/references/python-node.md#action-server).

## Lifecycle or plain node

A lifecycle node has the states unconfigured, inactive, active and finalized, driven from outside.

| Step | Holds |
|---|---|
| configure | settings, memory, publishers and subscriptions kept for the node's life |
| activate | what is held only while running, such as device access; keep it quick |
| deactivate, cleanup | the reverse of activate and configure |

Choose it when bringup must check one part before another starts, when one part restarts alone, or when a device
must be released while the system runs. Name who drives the transitions: launch (`autostart`), a lifecycle manager
node, or a person with `ros2 lifecycle`. A lifecycle node with no driver stays unconfigured and silent.

## Process layout

Process layout is a deploy-time choice for components. Separate processes isolate faults and are easier to debug.
One container lowers overhead and allows intra-process delivery. Start separate; compose the chain that carries
large or fast data.

## QoS

A connection forms when the subscription requests no more than the publisher offers. Defaults are keep last 10,
reliable, volatile. Services use volatile so that a restarted server gets no old requests. The compatibility
table and code are in [nodes/qos](../../nodes/references/qos.md).

## Executor

One single-threaded executor serves most nodes: callbacks run one at a time and share state safely. Use a
multi-threaded executor when one callback waits or runs long while others must be served, and give it callback
groups. See [nodes/executors](../../nodes/references/executors.md).

## Sources

- [Interfaces: topics, services, actions](https://docs.ros.org/en/jazzy/Concepts/Basic/Interfaces-Topics-Services-Actions.html)
- [Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html)
- [Quality of Service settings](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
- [Actions](https://design.ros2.org/articles/actions.html)
- [Managed nodes](https://design.ros2.org/articles/node_lifecycle.html), by Geoffrey Biggs and Tully Foote

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)) and design.ros2.org
([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)), by Open Robotics, contributors and the page authors.
Changed from the originals. Checked 2026-12-07 for Jazzy.
