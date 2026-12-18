# Health verdicts

What `power_health`, `computer_health` and `health_summary` say, and why. Every verdict is only reported: nothing
stops or slows the rover because of it. Every limit is in [limits.yaml](../../../../configs/health/limits.yaml), and
**every number there is a placeholder until the bench test** with the real battery and power box.

## Topics

| Topic | Type | From | Rate |
|---|---|---|---|
| `health/power` | `diagnostic_msgs/DiagnosticArray` | `power_health` | 1 Hz |
| `health/computers` | `diagnostic_msgs/DiagnosticArray` | `computer_health` | 1 Hz |
| `health/summary` | `diagnostic_msgs/DiagnosticArray` | `health_summary` | 1 Hz |

The first status of each array is the whole domain: its `level` (ok, warn, error), a `message` that gives the reasons
in words, and the `state` among its values. One status for each part follows. The array has the same shape as
`mobility/health`.

## How a level is decided

A limit is a band: a warn level, usually an error level, and a margin.

- A reading past a limit raises the level at once. A value equal to the limit is not past it.
- The level clears only when the reading has come back past the limit by the margin, so it does not flicker at the
  edge. An error steps down to warn, and warn to ok, each past its own margin.
- A reading that is not a number is shown as `not_available` and is never judged. A dead sensor does not make a
  state by itself. A BMS that stops answering does, through `bms_silent`.

When several problems apply, the worst level names the state. At the same level the order below decides. The message
joins the reasons of all of them, the named one first.

## Power: `health/power`

| State | Level | Reads as | Order |
|---|---|---|---|
| `link_lost` | error | no packet from the power box for `packet_timeout`, or never. The other readings are shown as `stale` | 1 |
| `bms_silent` | error | packets arrive, but the BMS has not answered the box for `bms_timeout`, or never, once the box has run `bms_start_grace` | 2 |
| `bms_fault` | error | the charge or the discharge MOSFET is off | 3 |
| `low_battery` | warn, then error | pack voltage or charge under its band | 4 |
| `hot` | warn, then error | the hottest BMS sensor or the box temperature over its band | 5 |
| `cell_imbalance` | warn | the largest minus the smallest cell over `cell_gap.warn` | 6 |
| `humid` | warn | box humidity over `humidity.warn` | 7 |
| `ok` | ok | none of the above | |

A silent BMS hides its old values: voltage, charge, cells and cell temperatures are not judged while it is silent.
The box temperature and humidity still are. If the box's buzzer sounds, the message says so.

| Status | Shows |
|---|---|
| `health/power/battery` | `voltage`, `current` (A, positive while discharging), `soc`, `cell_gap`, `cell_temperature`, `bms_age` |
| `health/power/power_box` | `temperature`, `humidity` |
| `health/power/link` | `age` of the last packet, `link_loss`, `wifi_rssi`, `buzzer_alarm`, `uptime` |

## Computers: `health/computers`

The Pi runs this node and reads the monitors of every computer over the shared ROS domain. One status for each
computer in `watched` of
[computer_health.yaml](../../../../configs/health/nodes/computer_health.yaml).

| State | Level | Reads as | Order |
|---|---|---|---|
| `silent` | error | no reading for `silent_timeout`, or never | 1 |
| `under_voltage` | error now, warn since boot | the flags of `vcgencmd get_throttled` (Raspberry Pi only) | 2 |
| `throttled` | warn | the firmware throttles the CPU now | 3 |
| `hot` | warn, then error | `cpu_temperature` over its band | 4 |
| `ok` | ok | none | |

A computer that does not have the flags (Jetson, NUC) shows them as false. Load, memory and disk are shown and not
judged.

## Summary: `health/summary`

The domains are `power`, `computers`, `mobility` (`mobility/health`), `can` (`can/can0/health`, the drive bus) and
`can_second` (`can/can1/health`, the payload bus). The top status has the worst level, and its `state` is `<domain>:<state>`.

| A domain that | Shows |
|---|---|
| reports | its level, `state` and message, as they came |
| is `required` and silent for `summary_timeout`, or never reported | error, `silent` |
| is not required and silent | `stale`, "not running", and does not count |

`required` is `power` and `computers`, so a bench with no drive or CAN bus is not an error. `CanHealth` carries no
level, so the summary makes one: an error for a manager that is not connected, a bus that is `bus off` or `not
connected`, a driver whose diagnostics do not arrive, or a board in `BoardHealth` that is unhealthy or lost. A bus in
`error warning` or `error passive` still carries traffic: it is a warning, `bus_warning`, as `can_supervisor` shows it.
A manager that is not connected is one problem, not also a bus error. A board that is stopped by command, or not
judged yet, is not an error.

## Not here

- Any action on a verdict: stopping, slowing, or muting the buzzer.
- BMS fault codes and balancing: `BatteryReadings` has no such fields. `bms_fault` is a MOSFET that is off.
- A cross-check of the battery pin of the power box against the BMS voltage.
- Memory, disk and load limits.
- The base station display.
