# YAML, msg, srv and action files

These files are read by people tuning or connecting the rover. Comments carry meaning, unit and reason.

## YAML

| Place | Says |
|---|---|
| Top of file | who reads the file, and its load order against other files |
| Tunable key | meaning and unit, plus the reason for a surprising value |
| Off switch | the value that turns the feature off, such as `0: off` |
| Value repeated elsewhere | the other place that must stay equal |

For a battery monitor:

```yaml
# Settings shared by every target. The file of a target is loaded after this one and may
# override any key.

battery_monitor:
  ros__parameters:
    low_voltage: 22.0  # V, 6 cells near empty; 0: off
    clear_hold: 5.0  # s, the voltage stays above the limit this long before the warning clears
```

`contract.yaml` records a package's topic names and types, and
[agrees with the YAML](../../../../ros2/skills/nodes/references/names.md#agreement-with-contractyaml) that sets them.

## msg, srv, action

| Place | Says |
|---|---|
| Top of file | purpose, and who publishes, serves or accepts it |
| Physical field | unit, sign and frame |
| Constant, flag bit | what it means when set |
| srv and action parts | what a refused or failed request returns |

For a battery message:

```text
# State of one battery pack. Published by the battery monitor.
# Current is positive while discharging.
# A value that is not known is NaN.

uint16 VOLTAGE_VALID=1      # voltage is fresh and usable

string pack                 # drive or logic
float64 voltage             # V
uint16 flags
```

A message is a data class generated from this file, so its comments are its class documentation. Where use takes
more than setting fields, show it in the README of the message package. For the message above:

```python
from rover_msgs.msg import BatteryReading

reading = BatteryReading(pack="drive", voltage=24.1, flags=BatteryReading.VOLTAGE_VALID)
voltage_usable = bool(reading.flags & BatteryReading.VOLTAGE_VALID)  # True
```

Pass floats to float fields: an integer can abort the process or send wrong values. A change to
`src/interfaces` affects everyone, so say so in the pull request, and move every user of a changed message.

## Prove the comments and examples

1. Trace each unit, default, off value and load order to the code that reads it (`declare_parameter`, the launch
   file's `parameters=` list, or the publisher).
2. For interfaces, run `python3 -I .claude/skills/ros2/skills/interfaces/scripts/lint_msgs.py src/interfaces`. It checks
   comments and units on physical fields.
3. Build with `rover build rover_msgs`, then run a usage example in a sourced shell.
4. Run `rover check` and `rover test <package>`.
