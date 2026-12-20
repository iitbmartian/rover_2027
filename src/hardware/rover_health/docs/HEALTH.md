# Health verdicts

What `computer_health` says, and why. The power box has no verdict: `health/power_box` is a reading of the current, the battery voltage, the temperature and the humidity. The verdict is only reported: nothing
stops or slows the rover because of it. Every limit is in [limits.yaml](../../../../configs/health/limits.yaml), and
**every number there is a placeholder until the bench test** with the real battery and power box.

## Topics

| Topic | Type | From | Rate |
|---|---|---|---|
| `health/computers` | `diagnostic_msgs/DiagnosticArray` | `computer_health` | 1 Hz |

The first status of each array is the whole domain: its `level` (ok, warn, error), a `message` that gives the reasons
in words, and the `state` among its values. One status for each part follows. The array has the same shape as
`mobility/health`.

## How a level is decided

A limit is a band: a warn level, usually an error level, and a margin.

- A reading past a limit raises the level at once. A value equal to the limit is not past it.
- The level clears only when the reading has come back past the limit by the margin, so it does not flicker at the
  edge. An error steps down to warn, and warn to ok, each past its own margin.
- A reading that is not a number is shown as `not_available` and is never judged.

When several problems apply, the worst level names the state. At the same level the order below decides. The message
joins the reasons of all of them, the named one first.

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

## Not here

- Any action on a verdict: stopping, slowing, or muting the buzzer.
- A verdict on the power box and the battery. The readings are shown and not judged.
- Memory, disk and load limits.
- The base station display.
