# Diagram templates

Mermaid, for PR text and sequence diagrams. For a page in the repository, take the nodes and edges from a template
and write them as an [SVG source](svg.md).

Copy the nearest one, then replace every name, number and branch with facts from the code or a run. Each block
renders with `scripts/render_check.py`. The rover examples are snapshots: reread the named source before reuse.

| Template | Type |
|---|---|
| [Algorithm](#algorithm) | flowchart, top down |
| [Debugging decision tree](#debugging-decision-tree) | flowchart tree |
| [CI pipeline](#ci-pipeline) | flowchart, left to right |
| [ROS 2 node graph](#ros-2-node-graph) | flowchart, left to right |
| [E-stop state machine](#e-stop-state-machine) | state |
| [Service call](#service-call) | sequence |
| [Action](#action) | sequence |
| [Hierarchy](#hierarchy) | mindmap or tree |

## Algorithm

The e-stop request rule, from `estop_latch.py` in `rover_drive_control`.

```mermaid
flowchart TD
    accTitle: E-stop request rule
    accDescr: A stop request engages at once. A release request releases only after a quiet hold-off.
    start([Request arrives]) --> note[Measure time since the previous request, restart the hold-off]
    note --> stop{Stop requested?}
    stop -->|yes| engage[Engage the stop]
    stop -->|no| held{Previous request within the hold-off?}
    held -->|yes| keep[Keep the current state]
    held -->|no| release[Release the stop]
    engage --> done([Return the state])
    keep --> done
    release --> done
```

## Debugging decision tree

Questions are decisions, answers are edge labels, and each leaf is an action.

```mermaid
flowchart TD
    accTitle: A subscriber receives nothing
    q1{Topic listed by ros2 topic list?}
    q1 -->|no| a1[Start the publisher, check its namespace]
    q1 -->|yes| q2{Publisher count above zero?}
    q2 -->|no| a2[Compare topic names and remaps on both sides]
    q2 -->|yes| q3{QoS compatible in ros2 topic info -v?}
    q3 -->|no| a3[Match reliability and durability]
    q3 -->|yes| q4{ros2 topic echo shows messages?}
    q4 -->|no| a4[Check the publisher's timer and conditions]
    q4 -->|yes| a5[Debug the subscriber callback]
```

## CI pipeline

The jobs of `.github/workflows/ci.yml`. Edges follow `needs`.

```mermaid
flowchart LR
    accTitle: CI jobs
    scope[0 scope] --> lint[1 lint]
    lint --> unit[2 unit]
    lint --> ros2[3 ros2]
    lint --> firmware[3 firmware]
    unit --> gate{{gate: required check}}
    ros2 --> gate
    firmware --> gate
```

The `gate` job also needs `scope` and `lint`. Those two edges are cut because the chain already shows the order.

## ROS 2 node graph

Rounded boxes are nodes, slanted boxes are topics, and arrows point the way the data moves. The source is
`contract.yaml` of `rover_drive_control`, cut to the drive command and e-stop path.

```mermaid
flowchart LR
    accTitle: Drive command and e-stop path
    teleop(teleop)
    estop(estop)
    kin(swerve_kinematics)
    ctrl(wheel_controller)
    cmd[/cmd_vel/]
    req[/safety/estop_request/]
    state[/safety/estop, latched/]
    set[/mobility/wheel_setpoints/]
    effort[/mobility/effort_cmd/]
    teleop --> cmd --> kin --> set --> ctrl --> effort
    teleop --> req --> estop --> state --> ctrl
```

Write relative topic names, as the contract does. Quote a label that starts with `/` in a rectangle
(`a["/cmd_vel"]`), because `[/` opens the slanted shape. For a graph with one publisher and one subscriber per topic, put the topic on the edge: `a -->|cmd_vel| b`.
Show services and actions as dotted edges (`-.->`) and name them on the edge.

## E-stop state machine

From `estop_latch.py` and `estop_node.py`: the hold-off is the `holdoff` parameter (0.7 s by default), and the
starting state follows `start_stopped` (false by default). This is the software stop only.

```mermaid
stateDiagram-v2
    accTitle: Software e-stop states
    state "Released" as released
    state "Stopped" as stopped
    [*] --> released: start_stopped false
    [*] --> stopped: start_stopped true
    released --> stopped: stop request
    stopped --> released: release request after a quiet hold-off
    stopped --> stopped: stop request, or release within the hold-off
```

A safety state machine shows every state, every cause of a change and what happens to a request that is refused.

## Service call

`safety/estop_request` on `estop` (`std_srvs/srv/SetBool`).

```mermaid
sequenceDiagram
    accTitle: Releasing the e-stop
    participant op as Operator
    participant node as estop
    op->>node: safety/estop_request, data false
    alt last request closer than the hold-off
        node-->>op: success false, refused
    else hold-off passed
        node-->>op: success true, released
    end
```

## Action

`navigate_to_pose` (`nav2_msgs/action/NavigateToPose`): the standard ROS 2 action exchange.

```mermaid
sequenceDiagram
    accTitle: Navigate to a pose
    participant client as Action client
    participant server as bt_navigator
    client->>server: send goal
    alt goal rejected
        server-->>client: rejected
    else goal accepted
        server-->>client: accepted
        client->>server: request result
        loop while the goal runs
            server--)client: feedback
        end
        opt client cancels
            client->>server: cancel goal
            server-->>client: cancel accepted
        end
        server-->>client: result: succeeded, aborted or canceled
    end
```

## Hierarchy

A small hierarchy reads best as a flowchart, which also takes edge labels (a TF tree names its publisher there).

```mermaid
flowchart TD
    accTitle: Frame tree
    map -->|SLAM| odom
    odom -->|EKF| base_footprint
    base_footprint -->|robot_state_publisher| base_link
```

The publishers above are examples. Read them from `ros2 run tf2_tools view_frames` on the running system.

For folders and file lists, use a plain text tree in a `text` fence: it diffs and renders everywhere.

```text
src/
  controls/
    rover_drive_control/
```
