---
name: design
description: >-
  Designs nodes and interfaces before code: topic, service, action or parameter, node split, QoS, lifecycle. Use
  for a new node or feature, or "topic or service?".
argument-hint: "[what to design]"
effort: high
---

# Design ROS 2 nodes and interfaces

Design from usage: who starts it, what they get back, and what the robot does when it goes quiet.

[plan:work](../../../plan/skills/work/SKILL.md) owns the polls, the approach comparison, the skeleton and the
approval gate. This skill adds the ROS content to those steps. Until the person approves the skeleton, the work is
reading only.

## When

| plan:work step | Add |
|---|---|
| 1 Look | read `contract.yaml` and launch files; list who already publishes or serves each thing |
| 2 Ask | the usage round, then the language poll |
| 3 Play back | one usage story: "the operator does X, Y happens, on Z the robot does W" |
| 4 Compare | options that differ in ROS pattern or node split, with the costs from the decision table |
| 5 Skeleton | the [additions](#skeleton-additions) below |

A question such as "topic or service?" needs only [Choose](#choose): answer it with the reason.

## Usage round

Read [references/usage-polls.md](references/usage-polls.md). Poll the topics that the request and the repository
leave open: Starter, Answer, Cancel, Readers, Silence, Load, Settings, Device. A request that settles them all
goes straight to the playback.

**Language: always ask**, for every new node, even when the answer looks obvious. Recommend Python, and C++ where
timing matters a lot: a fast control loop, device frame rates, images or point clouds.

## Choose

Read [references/decisions.md](references/decisions.md) for edge cases and
[references/patterns.md](references/patterns.md) for the node split. The team's defaults for names, QoS, frames and
ownership are in [docs/structure/nodes.md](../../../../../docs/structure/nodes.md).

| Choose | When the answers say | Watch for |
|---|---|---|
| topic | stream or state, any number of readers, streamed commands | one owner per command topic and transform; receiver timeout |
| service | one answer well under a second, caller needs success or refusal | `call_async`; a refusal carries a reason |
| action | longer than about a second, progress, cancel or replace | state the goal policy: reject, queue or replace |
| parameter | a setting, changed at start or by a person tuning | validate; mark start-only values; mode switches use a service or topic |
| lifecycle node | device needing configure and activate, ordered bringup, restart of one part | who drives the transitions |
| plain node | start and stop is all | it commands the safe state on exit |
| C++ component | images, clouds or high frame rates on one machine | intra-process comms; one crash takes the whole container |
| own process | fault isolation, Python, another machine | topic delay and restart behaviour |
| single-threaded executor | the default | callbacks return quickly |
| callback groups, multi-threaded | a callback must wait, or an action executes long | name the shared state |
| best effort, depth 5 | fresh sensor data beats complete data | subscribers must request best effort too |
| reliable, depth 1 to 10 | commands | add a timeout: delivery says nothing about a live sender |
| reliable, transient local, 1 | state published on change, late starters | both sides request it |
| reliable, deep queue | every sample counts, such as received bus frames | measure drops |

A node for a bus or device also lists its diagnostics, stats, dump and trace
([debuggable hardware](references/debuggable-hardware.md)).

Message types follow [ros2:interfaces](../interfaces/SKILL.md#choose-the-type). The number of nodes, topics and
conversions, and composition, follow [nodes.md](../../../../../docs/structure/nodes.md#one-node-or-several).

## Skeleton additions

On top of [the skeleton format](../../../plan/skills/work/references/skeleton.md):

- Each node line: class name, language, plain or lifecycle, own process or container, executor. Every node is a
  class ([ros2:nodes](../nodes/SKILL.md#every-node-is-a-class)).
- Each launch file and device driver: its class name.
- Each interface line: rate, QoS, owner, and what the receiver does on silence.
- Each action: its goal policy. Each parameter: start-only or tunable, and the config file that holds it
  ([one rule](../../../../../docs/structure/parameters.md#one-rule)).
- Each interface: placeholder and exact name ([names](../nodes/references/names.md)).
- A `why` line for each node, topic and conversion, and for the process layout.
- Nouns: add the SafeState and, for an action, the GoalPolicy.

```text
node speed_limiter (my_robot)    SpeedLimiterNode, C++, plain, own process, single-threaded
  why  limits and timeout sit in the node that commands the base
  sub  speed_command -> drive/speed_wanted  std_msgs/msg/Float64   50 Hz, reliable 1, owner: planner, silent past timeout: send 0
  pub  limited_speed_command -> drive/speedstd_msgs/msg/Float64   50 Hz, reliable 1, only publisher
  param max_speed, timeout, rate            start-only, config/speed_limit.yaml
```

Build with [ros2:nodes](../nodes/SKILL.md).

## Check

1. Every poll answer shows up as a name or a behaviour line.
2. Each command topic and transform has one owner, and each actuator path ends in a node with limits and a timeout.
3. The person picked the language of each new node.
4. Publisher and subscriber QoS of each line are compatible.
5. Each node, driver and launch file in the skeleton names its class and the logic classes it uses.
6. Each node, topic and conversion has its reason, and each parameter its config file.
7. The skeleton is approved before any file changes.
