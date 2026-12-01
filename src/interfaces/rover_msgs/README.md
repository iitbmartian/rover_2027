# rover_msgs

Messages, services and actions shared between packages. Other packages depend on this one and on nothing else
from the repo, so a change here reaches everyone.

| Message | Purpose |
|---|---|
| `WheelFeedback`, `WheelModuleState` | Wheel angles, speeds, validity and health from a drive adapter |
| `WheelNoiseMode` | Test control: makes a wheel relay publish Gaussian noise instead of the measurement |

## Rules

- One definition per file, CamelCase names, snake_case fields, units and signs in comments.
- State and telemetry messages carry a header.
- Append fields at the end. A breaking change is a new message name.
- From Python, pass floats to float fields.
- New files are found by a glob, so adding a message needs no CMake change.

```bash
colcon build --packages-select rover_msgs
colcon test --packages-select rover_msgs
```
