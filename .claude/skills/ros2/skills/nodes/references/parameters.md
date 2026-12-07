# Parameters

A parameter belongs to one node and lives as long as the node. Types: bool, int64, float64, string, byte array,
and arrays of bool, int64, float64 and string. Where values live and how files are laid out is in
[docs/structure/parameters.md](../../../../../../docs/structure/parameters.md).

## Declare

```python
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.node import Node

class DriveNode(Node):
    def __init__(self):
        super().__init__("drive")
        limit = ParameterDescriptor(
            description="largest speed, m/s",
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0, step=0.0)])
        start_only = ParameterDescriptor(read_only=True)
        self._max_speed = self.declare_parameter("max_speed", 1.0, limit).value
        self._port = self.declare_parameter("port", "/dev/ttyUSB0", start_only).value
```

```cpp
// in the constructor of the node class
rcl_interfaces::msg::ParameterDescriptor start_only;
start_only.read_only = true;
max_speed_ = declare_parameter("max_speed", 1.0, start_only);
```

The default fixes the type. `timeout:=2` for a float parameter stops the node with `InvalidParameterTypeException`:
write `2.0`. Check finiteness yourself, since NaN is a valid double.

## Change at run time

| Callback | Does | Side effects |
|---|---|---|
| `add_pre_set_parameters_callback` | edit the list being set, such as adding a coupled value | none beyond the list |
| `add_on_set_parameters_callback` | return `SetParametersResult` to accept or reject | none: a later callback may still reject |
| `add_post_set_parameters_callback` | react to the accepted values | apply them here |

```python
class BatteryMonitorNode(Node):
    def check_parameters(self, params):
        try:
            self._with(params)  # a changed copy of the settings dataclass, checked as it is built
        except ValueError as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def apply_parameters(self, params):
        self._rule = ChargeRule(self._with(params))
```

The full pair is in [python-node](python-node.md). In C++ keep the returned callback handles as members, or the
callbacks are removed. A value copied into a variable at start stays as it was when the parameter is set later:
apply it in a post-set callback, or mark it `read_only`.

## YAML

```yaml
/arm/joint_limiter:        # node name with namespace; at the root, the name alone
  ros__parameters:
    max_speed: 1.0         # m/s
    pid:
      kp: 2.0              # declared as "pid.kp"
```

A key the node leaves undeclared is ignored without a message. Test files against the declared names.

## Which value wins

| Source | Order |
|---|---|
| code default | lowest |
| files and `-p` on the command line, entries of `parameters=` in launch | a later one wins |

The exception: values are grouped by the node name they are written under. A later `/**` value can lose to an
earlier block under the node's own name. On Jazzy, a named file followed by a `/**` file kept the named value, and
`-p a:=7` placed before a file with `/**` and named blocks lost to it. Write overrides under the node's name
(`-p node_name:a:=7`) and put them last.

## Command line

```bash
ros2 param list /joint_limiter
ros2 param get /joint_limiter max_speed
ros2 param set /joint_limiter max_speed 0.5
ros2 param describe /joint_limiter max_speed
ros2 param dump /joint_limiter > limits.yaml
ros2 param load /joint_limiter limits.yaml
ros2 run my_robot joint_limiter --ros-args --params-file limits.yaml -p max_speed:=0.5
```

`set` and `load` change a running robot's behaviour at once: ask the person first.

## Faults

| Symptom | Check |
|---|---|
| file value has no effect | top key against `ros2 node list`; spelling against `ros2 param list` |
| set succeeds, behaviour unchanged | value cached at start; add a post-set callback or `read_only` |
| set refused | reason in the reply: range, type, read-only or your callback |

## Sources

- [Parameters](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Parameters.html)
- [Using ros2 param](https://docs.ros.org/en/jazzy/How-To-Guides/Using-ros2-param.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
