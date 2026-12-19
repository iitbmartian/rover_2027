# Node split and patterns

Whether to make one node or several is set in
[docs/structure/nodes.md](../../../../../../docs/structure/nodes.md#one-node-or-several). This page gives the
shapes to reach for once that is decided.

## Guidelines from field evidence

Selected from Malavolta et al., who mined them from open-source ROS systems. The ids are theirs.

| Id | Guideline | In a design |
|---|---|---|
| I2 | keep core algorithms free of ROS | logic classes in a module beside a thin node class |
| N1 | group nodes and interfaces by responsibility | one feature, one folder |
| N3 | split work that runs at different rates | a 100 Hz loop and a 1 Hz report get their own timers or nodes |
| N6 | each node runs and tests alone | a fake publisher is enough to exercise it |
| N9 | keep the node count low | add a node for a named reason |
| B5 | configuration errors fail at bringup | check parameters in the constructor or configure |
| H1 | hardware and simulator offer the same interfaces | swap the adapter, keep the rest |
| S4 | one reachable run-stop path | brake topic every actuator owner follows |

## Command mux

Several sources, one actuator topic. One node subscribes to each source and publishes the winner.

```text
teleop  -> cmd_vel_teleop \
planner -> cmd_vel_auto   -> command_mux -> cmd_vel -> base controller
```

State the priority, how long a source keeps control after its last message, and the output when all are quiet.

## Watchdog on the receiver

The node that moves hardware notes when it last heard its input, by its own clock, and commands the safe state
after a timeout. It covers a dead sender, a lost link and a stuck process upstream. An example is in
[cpp-node](../../nodes/references/cpp-node.md).

## Adapter per target

Real hardware, simulator and fake each get an adapter node with the same topics, types, units and rates. Everything
above the adapter stays identical. For boards the adapter is the board node (decode and encode only) or, in a simulator,
an emulator of the board that answers on the same topics.

## Latched state

State that changes rarely (mode, map, armed) goes on a reliable, transient local, depth 1 topic. Publish on every
change. Add a slow repeat when readers must also know the publisher is alive.

## Manager node

One node drives the lifecycle transitions of others in a stated order, and reports which one failed. It holds the
order and leaves the work in the managed nodes. Check for an existing lifecycle manager before writing one.

## Signs of a poor split

| Sign | Change |
|---|---|
| two nodes exchange their whole state every cycle | merge them |
| one node opens a device and also plans | split the driver out |
| two publishers on one command topic | add a mux |
| a node only renames or forwards | remap in launch |

## Sources

- I. Malavolta, G. Lewis, B. Schmerl, P. Lago, D. Garlan,
  [Mining guidelines for architecting robotics software](https://research.chalmers.se/publication/549122/file/549122_Fulltext.pdf),
  Journal of Systems and Software 178, 2021, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
  Selected and reworded; changed from the original.
- S. Macenski, T. Foote, B. Gerkey, C. Lalancette, W. Woodall,
  [Robot Operating System 2: design, architecture, and uses in the wild](https://arxiv.org/abs/2211.07752),
  background reading.

The pattern descriptions are the team's own wording. Checked 2026-12-07.
