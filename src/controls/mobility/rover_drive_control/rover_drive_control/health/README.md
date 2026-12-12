# health

Shows whether data comes from every wheel and commands go to every wheel. Part of [rover_drive_control](../../README.md).

| Node | File | Job |
|---|---|---|
| `mobility_health` | `mobility_health_node.py` | listens, judges, publishes `mobility/health` at `publish_rate` |

| File | Holds |
|---|---|
| `health_rows.py`, `health_diagnostics.py` | the report as rows, and the `DiagnosticArray` |
| `guard_values.py` | the dynamic mode's guard values per joint, taken from `mobility/diagnostics` and kept for 2.0 s, no ROS |
| `rules/drive_health.py` | collects arrivals and builds the report, no ROS |
| `rules/drive_verdict.py` | the state of the drive from the wheel reports |
| `rules/wheel_links.py`, `rules/arrival_log.py`, `rules/health_limits.py` | per wheel links, arrival times and rates, the limits |

| Topic | Direction | Type |
|---|---|---|
| `mobility/wheel_feedback`, `mobility/effort_cmd`, `mobility/wheel_setpoints`, `cmd_vel` | in | as in [topics](../../../../../../docs/mobility/topics-and-messages.md) |
| `safety/estop`, `mobility/state` | in | `Bool`, `DriveState` |
| `mobility/diagnostics` | in | `DiagnosticArray` (guard values of `wheel_controller`) |
| `mobility/health` | out | `diagnostic_msgs/DiagnosticArray` |

Parameters: `configs/mobility/nodes/health.yaml`; the feedback timeout is read from `loops.yaml`
([parameters](../../../../../../docs/mobility/parameters.md#healthyaml-mobility_health)). States and levels:
[health](../../../../../../docs/mobility/health.md) and [HEALTH.md](../../docs/HEALTH.md).

Test: `src/tests/unit/controls/mobility/rover_drive_control` (`test_drive_health.py`, `test_health_rows.py`,
`test_arrival_log.py`, `test_guard_values.py`) and `src/tests/ros2/controls/mobility/rover_drive_control/test_mobility_health.py`.
