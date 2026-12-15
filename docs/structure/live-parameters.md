# Live parameters and generic packages

How a node takes parameter changes while it runs, and what a hardware or library package keeps out of its code.
Where a value lives and how it is declared: [parameters.md](parameters.md).

## Live parameters

**Logic takes every value as class or function parameters, and the node exposes each one as a ROS parameter that
can change while the node runs.** The logic class holds no copy of a name or a number. Each parameter has one kind:

| Kind | Applied | Used for |
|---|---|---|
| live | at once, through a thread-safe setter or an atomic, while the node keeps running | timeouts, periods, rates, warning periods |
| restart | by the node rebuilding its own part once, `restart_delay` seconds after the first change (changes inside that window share the restart) | channel, topic name, depth, thread priority, the list of boards, a board node's id and frame rules |

A lifecycle node restarts through deactivate, cleanup, configure and activate. A node that was inactive runs cleanup
and configure only. `restart_delay` is a parameter in the node's YAML file and is itself live.

Every change is checked before it is set. A bad value is refused with the reason, and a refused value changes
nothing and starts nothing. A refused value is reported, never clamped.

`rover_can_bus` holds this in `LiveParameters`: a node lists one `ParameterEntry` per parameter (name, kind, check) and
gives `LiveParameters` an apply function for live values and a restart function.

```cpp
// can_bus/live/bus_parameter_table.cpp
table["command_timeout"] = {ParameterKind::kLive, ParameterChecks::above_zero("command_timeout")};
table["channel"] = {ParameterKind::kRestart, ParameterChecks::interface_name("channel")};

// inside the node's constructor, after every parameter is declared
live_ = std::make_unique<LiveParameters>(
  get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
  entries, restart_delay,
  [this](const std::string & name, const rclcpp::ParameterValue & value) {use(name, value);},
  [this]() {restart_self();});
```

A restart can also keep the hardware safe. A board node (`rover_can_boards`) sends its board's stop before it
rebuilds and then answers commands with the stop until a zero command arrives, so a parameter change never causes
motion. Its table is one more example of the rows:

```cpp
// rover_can_boards/board/board_parameter_table_logic.cpp
rows["health_period"] = live(Checks::above_zero("health_period"));
rows["node_id"] = restart(Checks::whole_number("node_id", 0, 255));
```

`ros2 param set <bus node> command_timeout 0.2` takes effect at once. `ros2 param set <bus node> channel can1`
restarts the bus after `restart_delay`. The lists for the driver and the manager are in
[driver](../can/driver.md#live-parameters) and [manager](../can/manager.md#live-parameters). A new node that takes
changes declares its parameters without read-only, gives each a kind and a check, and keeps its logic taking every
value as an argument. The Python callbacks are in
[ros2:nodes parameters](../../.claude/skills/ros2/skills/nodes/references/parameters.md#change-at-run-time).

## Generic package

**A hardware or library package carries no node, bus, board, topic or service name and no tuning number in its code,
launch file or config.** Every such value lives in `configs/` YAML and is declared by type alone. A parameter left
unset is refused with a message that names the parameter and the file it belongs in.

- A lifecycle node with a bad or missing parameter still loads, stays unconfigured and reports the reason on
  `/diagnostics`, with a fallback report period taken from another value so the report keeps coming
  (the `can_bus` driver). A plain node may exit instead, with a message that names the parameter and its file
  (`can_manager`, `can_supervisor`). Silent death is the one outcome to avoid.
- The only name in code is the node's role name in its constructor (`can_bus`, `can_manager`).
- Protocol facts stay in code: frame bits, byte counts, id layouts. Validation limits stay in code too, such as
  "bitrate between 1 and 1000000".
- The package's launch file reads the names and values from `configs/` and passes them on. It holds no fallback.
- A second package takes the same values from the same files, so a rename is one edit.

In `rover_can_bus`, `ParameterReader::required<double>("period", "s", "supervisor.yaml")` declares `period` type-only. When
nobody sets it, the node stops with `parameter period is not set; it belongs in configs/can/supervisor.yaml`. The
values sit in `configs/can/`: `driver.yaml`, `manager.yaml`, `supervisor.yaml`, `names.yaml`, `buses.yaml`.
