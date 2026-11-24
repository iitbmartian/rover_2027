# rover_msgs

All messages, services and actions shared between packages. Every other package depends on this one and on
nothing else from the rest of the repo, so a change here reaches everyone. Say so in the PR description and
announce it after the merge.

- **Group:** interfaces
- **Owner:** Ram
- **Tests:** `colcon test --packages-select rover_msgs`

## Messages

| Message | Purpose |
|---|---|
| `WheelNoiseMode` | test control that makes a wheel relay publish Gaussian noise instead of the real measurement |

## Rules for definitions

- One message per file, CamelCase name, snake_case fields. A leading comment says what it is for.
- Every physical field says its unit and sign in a trailing comment.
- State and telemetry messages carry a header.
- Append fields at the end, never reorder, retype or remove. A breaking change is a new message name.
- From Python, pass floats to float fields (`0.0`, not `0`). The generated type accepts an integer, then
  publishing aborts the process, or in a release build sends wrong values.
- New files are picked up by a glob, so adding a message needs no CMake edit.
