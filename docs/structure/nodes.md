# Nodes and interfaces

## What goes where

| Code | Place |
|---|---|
| maths, state machines, protocol framing, filtering | a plain class with dataclasses for its data, no `rclpy`, time and input passed in |
| device access | one class behind a small interface, so a fake can stand in |
| parameters, publishers, subscribers, timers, message conversion | the node |
| QoS profiles, frame names, joint order | one module shared by those who use them |
| which nodes run, remaps, parameter files | launch files |

New logic follows the [object-oriented rules](../../.claude/skills/code/skills/principles/references/oop.md). Existing
module functions move into classes through a planned task of their own.

A node and the plain modules that serve it live in the same [feature folder](folders.md#feature-folders).

**Thin node:** a node callback converts the message, calls the logic and publishes the result. Time and plain
values go in, a result with its reason comes out, and the node logs it. Maths, state, filtering and value checks
(in a motor driver, the ramp limit and encoder rounding) sit in plain classes. Unit tests call these free of
`rclpy`, `tf2_ros` and message packages.

## One node or several

Choose the architecture the problem needs: clean and efficient, with as few nodes, topics and message conversions as
will do the job, and composition where timing or bandwidth matters. A design says why each one is there.

Make a separate node when it needs its own rate, can fail or restart alone, owns a device, runs on another
machine, or must be swappable (real hardware and simulator, two planners). Keep it one node when the parts share
state every cycle, since a topic between them adds delay and failure cases for nothing.

- One owner per device, per output topic that commands an actuator, and per transform. Two command sources go
  through one multiplexer node with stated priority.
- The node that commands an actuator enforces the limits and the input timeout. Upstream nodes are not trusted
  to do it.
- On exit it commands the safe state. A node stops on SIGINT and SIGTERM even with no `/clock`.
- High-bandwidth chains (images, point clouds) are C++ components in one container.
- Hardware drivers that need configure and activate steps (camera, CAN bus) are lifecycle nodes. A plain node
  is enough when start and stop is all there is.

## Topic, service or action

| Use | When |
|---|---|
| topic | a stream or a state anyone may read |
| service | a short request with one answer, done well under a second |
| action | takes longer, reports progress, can be cancelled |
| parameter | a setting that rarely changes. Not a command channel |

The message type follows [ros2:interfaces](../../.claude/skills/ros2/skills/interfaces/SKILL.md#choose-the-type).
Never call a service synchronously inside a callback.

## Names

- Node and topic names are lowercase with underscores. Topics are relative (`cmd_vel`, `arm/joint_command`),
  prefixed with the subsystem when the name is not standard. A node writes a placeholder, and launch remaps
  it to the name in YAML ([names](../../.claude/skills/ros2/skills/nodes/references/names.md)).
- Board data has the board in its name: `can/<board>/rx` and `tx` for raw frames, `hw/<board>/<what>`
  (`state`, `command`, `health`) for what its board node decodes, is sent or reports (`hw/fr/state`, `hw/fr/command`,
  `hw/elbow/state`). A board node is named `<board>_board`. The names are `defaults.topics` of `configs/can/boards.yaml`,
  their only home. `wheel_joints`, `arm_joints` and `arm_boards` are the nodes that talk to `hw/`; `mobility/` and the
  nodes above them never see it.
- Every instance of a role follows one pattern, the first one included. Nodes are `<role>_<instance>`
  (`can_bus_can0`, `can_manager_can1`), topics `<area>/<instance>/<thing>` (`can/can0/health`), and a node's services
  live under its own name (`can_bus_can0/set_boards`). The executable keeps the role name (`can_bus`) and the launch
  renames it with `-r __node:=can_bus_can0`, so a second bus is one more line in YAML.
- Standard names stay standard: `cmd_vel`, `joint_states`, `odom`, `imu/data`, `/tf`, `/diagnostics`.
- Units are SI, axes x forward, y left, z up (REP 103). Frames follow REP 105: `map`, `odom`, `base_link`.
  Ours adds `base_footprint` on the ground, 0.7225 m below `base_link`. The URDF hangs
  `chassis_link`, the CAD frame (x back, y up, z left), below `base_link` by a fixed rotation, and the wheel,
  steering and sensor links below that are in CAD frames, not REP 103 ones.
- A stamped message carries the node clock's time and a `frame_id`.

## QoS

| Data | Reliability | Durability | Depth |
|---|---|---|---|
| sensor streams | best effort | volatile | 5 |
| commands | reliable | volatile | 1 to 10 |
| state published only on change (mode, map) | reliable | transient local | 1 |

These are the values to write in YAML ([names](../../.claude/skills/ros2/skills/nodes/references/names.md)), and
`contract.yaml` records them. A mismatch connects nothing and says nothing.

### Names with `*` in `contract.yaml`

One entry stands for every board, bus or wheel: `can/*/tx`, `can_bus_*/set_boards`, `hw/*/command`. `*` is one name
segment and never crosses a `/`. It is a whole segment or the start or end of one. Names that are one fixed topic stay
exact. `contract_check`, `wiring_check`, `interface_check` and `frame_check` read `*` the same way, through `NamePattern`. List the boards
as `can/*/tx`, not one entry per board, and the computers as `health/computers/*`. A contract stays general: one entry
for each family, and a `note:` that holds only what the name and type leave open. `by:` takes one group, a list or `"*"`. The full rules are in
[names](../../.claude/skills/ros2/skills/nodes/references/names.md).

## Callbacks and time

Callbacks return quickly. Periodic work runs on a timer whose rate is a parameter. Use more than the default
single-threaded executor only with callback groups chosen for a reason, and say which state they share. Stale
input is detected by receipt time on the node's clock. A hardware node that fails reports it on `/diagnostics`.

## Launch

- Each package has one launch file that starts every part of the package, each part with its values from `configs/`
  (`can.launch.py` starts the driver and manager of every bus and the supervisor). Board and device nodes that belong
  to other packages stay in their own launch files, as the board nodes of `rover_can_boards` do in `boards.launch.py`. The launch is for development and its launch test.
- `rover_bringup` includes those and adds the cross-group wiring, one top-level file per machine and one for
  simulation. Shared pieces are included, not copied.
- What differs between runs is a launch argument with a description, such as `use_sim_time`. Its starting value comes
  from YAML ([ros2:nodes launch](../../.claude/skills/ros2/skills/nodes/references/launch.md)).
- No logic in launch files beyond choosing and wiring.
