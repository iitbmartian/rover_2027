# Interface file syntax and naming

## Files

| Kind | Folder | Sections, split by `---` | Full type name |
|---|---|---|---|
| message | `msg/` | one | `pkg/msg/Name` |
| service | `srv/` | request, response | `pkg/srv/Name` |
| action | `action/` | goal, result, feedback | `pkg/action/Name` |

Any section may be empty. A service cannot contain a service. File names are UpperCamelCase and alphanumeric.
Keep interfaces in their own CMake package; Python and C++ nodes both use the generated types.

## Fields

```text
<type> <name> [default]
```

| Type | Notes |
|---|---|
| `bool`, `byte`, `char` | `byte` is `bytes` in Python |
| `int8` to `int64`, `uint8` to `uint64` | range checked in software where the language type is wider |
| `float32`, `float64` | pass a float from Python (`0.0`) |
| `string`, `wstring` | `string<=16` bounds the length |
| `pkg/Name` | another message; inside the same package write `Name` alone |
| `builtin_interfaces/Time`, `Duration` | stamps and time spans |

| Array | Syntax |
|---|---|
| fixed | `float32[4]` |
| unbounded | `float32[]` |
| bounded | `float32[<=8]` |
| bounded strings in a bounded array | `string<=10[<=5]` |

Field names are lowercase letters, digits and underscores. They start with a letter, never end with an underscore
and hold no double underscore.

Defaults work for built-in types and arrays of numbers: `uint8 retries 3`, `string name "arm"`,
`int32[] samples [-1, 0, 1]`. Leave nested messages and string arrays without a default.

## Constants

```text
uint8 STATE_IDLE=0
uint8 STATE_ACTIVE=1
uint8 state            # one of STATE_*
```

Constant names are UPPERCASE. They put the allowed values of a field in the definition itself.

## Examples

```text
# State of one battery pack, published by its driver.
std_msgs/Header header
float32 voltage          # V
float32 current          # A, positive while discharging
float32[<=8] cells       # V per cell
```

```text
# Set the current limit. A refused request carries the reason.
float32 limit            # A
---
bool success
string reason
```

```text
# Drive straight for a distance.
float32 distance         # m, positive forward
---
bool success
---
float32 remaining        # m
```

## Large and fast data

A large array of nested messages is slow to serialise: measure first. For large data, a standard packed type such as
`sensor_msgs/PointCloud2` or `sensor_msgs/Image` costs much less and keeps the ROS tools working.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| import fails after adding a file | package rebuilt, `install/setup.bash` sourced again | rebuild, open a new shell |
| `ros2 interface show` shows the old fields | which `install/` is sourced: `ros2 pkg prefix <pkg>` | source the right workspace |
| build fails on a nested type | `find_package`, `DEPENDENCIES`, `package.xml` | add all three |
| process aborts with ``Assertion `PyFloat_Check(field)' failed`` | an integer assigned to a float field | pass `0.0`, or convert with `float()` |
| two machines see the topic while data stays absent | `ros2 topic info -v` type hash on both | build both from the same definition |

## Sources

- <https://docs.ros.org/en/jazzy/Concepts/Basic/About-Interfaces.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Creating-an-Action.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/DDS-tuning.html>
- <https://design.ros2.org/articles/interface_definition.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors, and from
design.ros2.org ([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)), by its authors. Changed from the
original. Checked 2026-12-07 for Jazzy.
