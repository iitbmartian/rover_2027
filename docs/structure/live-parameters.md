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

The Python adapters of the boards (`wheel_boards`, `arm_boards`) use the same rows. `rover_node_kit` holds the
checks, the table of a node, the restart burst and the wait for a zero (`node/live_changes.py`) and their rclpy
wiring (`node/live_parameters.py`); each node has its table next to its logic. A change is checked whole, so a pair
such as a start effort below a stop effort is judged with the values the change would leave.

| Node | Live, applied at once | Restart, rebuilt `restart_delay` after the first change |
|---|---|---|
| `wheel_boards` (`WheelParameterTable`) | `max_duty`, `deadband`, `joints.<joint>.deadband`, `start_effort`, `stop_effort`, `update_rate`, `min_send_interval`, `repeat_after`, `effort_timeout`, `feedback_max_wait`, `max_stamp_offset`, `drive_rate_window`, `drive_speed_new_weight`, `drive_speed_weight_period`, `steer_filter.*`, `steer_filter.<wheel>.r_magnet`, `steer_filter.<wheel>.r_rate`, `source_timeout`, `health_timeout`, `restart_delay`, `calibration.*` | `feedback_source`, `require_health`, the depths, `topics.*`, `wheel.*`, `joints.<joint>.cmd_sign`, `read_sign` and `read_scale` |
| `arm_boards` (`ArmParameterTable`) | `lock.*`, the axis limits, `timing.*`, `restart_delay` | `motors.*`, `axes.<axis>.board`, `gear_ratio`, `zero_offset_turns`, `invert`, `odrive.*` |

Both stop their boards before a restart rebuilds anything: every commanded board gets its zero duty or zero axis
velocity on the topics in use, the node then refuses motion until a zero command arrives (`wheel_boards`: every
effort at or below `stop_effort`; `arm_boards`: every `arm/motor_command` value zero), and a rebuild that fails keeps
the old parts, the stops and the wait. A brake stays engaged across it.

These nodes take their live values at once and refuse the ones they use at start only, with the words "read at start":

| Node | Live | At start only |
|---|---|---|
| `wheel_controller` (`LoopParameterTable`) | every gain, the rates, the timeouts, `steer_release`, `cos_scaling`, `brake_hold`, `stale_brake` | `remote`, `remote_config_period`, `sync_to_feedback`, `feedback_msg` |
| `swerve_kinematics` (`SteeringParameterTable`) | the limits, the ramps, the timeouts, the rates | the steering modes, `kinematics_file`, the message types, `seed_from_feedback` |
| `mobility_health` | the timeouts, `zero_command` | `rate_window`, `publish_rate`, the message types, `remote` |
| `arm_joint_control` (`JointParameterTable`) | the tops, `arm_speed_scale`, the ramps, `jog_timeout` | `update_rate`, `idle_zeros`, `pitch_same_way` |
| `teleop_joy` | the ramps, `deadband`, `expo`, `joy_timeout`, the axes and buttons, the dead man | the names, `update_rate`, `speed_scale`, `idle_zeros` |

A change never makes a step in motion by itself: the wheel loops keep their integrators, a lower speed limit and a
higher arm top are reached by the ramps, and a moved joystick control waits until the sticks are centred.

The launches of the drive and arm nodes use `RestartableNode` (`rover_node_kit`): a node that ends after a SIGINT is
started again and reads its files, which is how the Parameters screen restarts one. A node that crashes stays down.
The screen takes the kinds from the tables above through `tools/params/page.yaml`: a new node gets a line there.

`rover params watch` sends the values of a saved YAML file to these nodes; `rover up` does the same and copies the file
to the Pi. Files that the boards are compiled from (`configs/can/boards.yaml`) are never sent.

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
