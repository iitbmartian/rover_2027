# Skeleton

The skeleton shows the intended code as names, so the person can catch a wrong model before code exists. Bodies,
signatures and values come with the build. It fits on about one screen. Cut larger work into stages, each with
its own skeleton and gate.

It has four blocks as a tree: **Nouns** (the main things the code talks about, in the team's words), **Files**,
**ROS** and **Config**. Comparisons and other facts go in tables, and every plan has the [test table](#tests).

## Marks

| Mark | Meaning |
|---|---|
| `+` | new |
| `~` | changed |
| `-` | removed |
| unmarked | context |

List each removal by name, so the person approves it by name.

## Files

Files nest classes, and classes nest methods. Nodes, launch files, drivers and tools each name their class,
following [object-oriented design](../../../../code/skills/principles/references/oop.md). Name every public class,
method and ROS callback, and mark a `dataclass`, an `interface` and a `property` after its name. A function appears
only as the [shell](../../../../code/skills/principles/references/oop.md#shells) a tool requires, such as `main`.
Give each test file its layer: `unit`, `ros`, `rostest` or `sim`.

## ROS names

Write `node name (package)`, then one line per interface: `sub`, `pub`, `srv`, `client`, `action`, `param` or
`tf`, with the name and the type name.

- Name: `placeholder -> exact name`, set in `config/names.yaml`
  ([names](../../../../ros2/skills/nodes/references/names.md))
- New message: `msg rover_msgs/Name`, with its field names. A message in use only gains fields, so a breaking
  change shows as a new message name, an old to new map and the deletion of the old message.

## Config

List each config file with the names of the parameters it holds. Every data value the work needs is one of them
([one rule](../../../../../../docs/structure/parameters.md#one-rule)). For firmware, list the configuration header
and its YAML file.

## Other languages

| Code | List |
|---|---|
| C++ | header and source, classes and structs, methods |
| C# | file, classes, records and structs, methods |
| Firmware | board, files, classes in C++ or structs and their functions in C, tasks or interrupts, CAN frame names |

## Example

Request: "warn the operator when the battery runs low".

Facts found first:

- The motor driver reads the pack voltage and publishes it as `power/voltage` (`driver_node.py`).
- The package has a feature folder for the motor and none for the battery.

Answers from the polls: the operator gets a warning, driving continues, and the warning clears after the voltage
stays above the limit for a hold time.

```text
Nouns   BatteryMonitor, LowLimit, ClearHold

Files
  src/hardware/rover_power/
    + rover_power/battery/battery_monitor.py
        + BatterySettings                    dataclass
        + BatteryMonitor
            + update
            + is_low                         property
    + rover_power/battery/battery_monitor_node.py
        + BatteryMonitorNode
            + on_voltage
        + main
    + scripts/battery_monitor
    ~ CMakeLists.txt   config/power.yaml   contract.yaml   README.md
  src/tests/
    + unit/hardware/rover_power/test_battery_monitor.py       unit
    + ros2/hardware/rover_power/test_battery_monitor_node.py  ros

ROS
  + node battery_monitor (rover_power)
      sub    pack_voltage -> power/voltage      std_msgs/msg/Float32
      pub    battery_low -> power/battery_low   std_msgs/msg/Bool
      param  low_voltage
      param  clear_hold
      param  rate

Config
  ~ src/hardware/rover_power/config/power.yaml
      battery_monitor: + low_voltage  + clear_hold  + rate  + qos.pack_voltage  + qos.battery_low
  + src/hardware/rover_power/config/names.yaml
      battery_monitor: + pack_voltage  + battery_low
```

## Tests

One row per behaviour. The tests are written first ([test:write](../../../../test/skills/write/SKILL.md)).

| Behaviour | Edge cases | Layer | File |
|---|---|---|---|
| voltage below the limit raises the warning | at the limit, NaN, negative | unit | `test_battery_monitor.py` |
| warning clears after the hold time | dip during the hold, `dt` of zero | unit | `test_battery_monitor.py` |
| node publishes the warning | silent voltage, stale voltage, restart | ros | `test_battery_monitor_node.py` |

The approaches compared before this skeleton are in [approaches.md](approaches.md).
