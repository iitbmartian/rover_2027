# Debuggable hardware nodes

A node that talks to a bus or a device is designed so that a person finds a fault from the outside, while it runs.
Put these in the skeleton as lines of their own. `can_bus` of `rover_can_bus` is the worked example for a bus, and the board nodes of `rover_can_boards` for a
board ([bus README](../../../../../../src/hardware/can_bus/rover_can_bus/README.md),
[board README](../../../../../../src/hardware/can_bus/rover_can_boards/README.md#debugging)): each has a dump
service, child loggers and a live per-board frame trace.

| Need | Design | In `can_bus` |
|---|---|---|
| a status at a glance | diagnostics keys grouped by part: `link.*`, `rx.*`, `tx.*`, `board.<name>.*` | `BusDiagnostics` (`link.connected`, `rx.received`, `board.<name>.rate`) |
| numbers for plots and bags | one typed stats message on its own topic | `can/<bus>/bus_stats`, `CanBusStats` |
| state when other calls fail | a dump service that replies in any lifecycle state, with the reason a node does not run | `can_bus_can0/dump`, `std_srvs/Trigger` |
| logs by part | a child logger for each part, so a filter picks one | `get_logger().get_child("rx")`, `"tx"`, `"watchdog"`, `"link"` |
| frames of one device | a live trace per device, with a direction and a throttle that are parameters | `FrameTrace` |

- Each output is one class in a `report/` folder, and the node only calls them
  ([roles in a folder](../../../code/skills/structure/references/cpp.md#roles-in-a-nodes-folder)).
- The trace, like every tuning value, is a live parameter
  ([live parameters](../../../../../../docs/structure/live-parameters.md#live-parameters)).
- A bad or missing parameter leaves the node loaded, with the reason on diagnostics
  ([generic package](../../../../../../docs/structure/live-parameters.md#generic-package)).
