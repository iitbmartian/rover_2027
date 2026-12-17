# Parameters

A parameter belongs to one node and lives as long as the node. Types: bool, int64, float64, string, byte array,
and arrays of bool, int64, float64 and string. Where values live and how files are laid out is in
[docs/structure/parameters.md](../../../../../../docs/structure/parameters.md).

## Declare

Declare with the type alone, then check that a value arrived
([one rule](../../../../../../docs/structure/parameters.md#one-rule)).

```python
from rclpy.node import Node
from rclpy.parameter import Parameter

from my_robot.params import RequiredParameters


class DriveNode(Node):
    def __init__(self):
        super().__init__("drive")
        required = RequiredParameters(self, "config/drive.yaml")
        self._max_speed = required.read("max_speed", Parameter.Type.DOUBLE)
        self._port = required.read("port", Parameter.Type.STRING, read_only=True)
```

`RequiredParameters` is in [python-node](python-node.md#required-parameters-paramspy). The C++ form is the
`required` method in [cpp-node](cpp-node.md#node-speed_limiter_nodecpp).

| Run on Jazzy | rclpy | rclcpp |
|---|---|---|
| declared by type, value left unset | `declare_parameter` returns a parameter whose `value` is `None`, and `get_parameter` raises `ParameterUninitializedException` | `declare_parameter<T>(name)` throws `UninitializedStaticallyTypedParameterException` |
| declared by type on a `LifecycleNode`, no override | not tested | `declare_parameter<T>(name, descriptor)` throws `rclcpp::ParameterTypeException`, not the exception of `Node`: check `get_parameter(name).get_type() == PARAMETER_NOT_SET` to report "not set" |
| `-p a:=2` for a double | `InvalidParameterTypeException`: write `2.0` | the same name |

A key with an empty value in a parameter file stops `rclpy.init` with the file's line. Check finiteness yourself,
since NaN is a valid double. A descriptor range would put limits in code: check limits in the settings dataclass
against values from YAML.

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

### Live and restart kinds

A node that takes changes while it runs gives each parameter a kind. A live one is applied at once. A restart one
makes the node rebuild its own part once, `restart_delay` after the first change, and a lifecycle node goes
deactivate, cleanup, configure, activate. The check runs first and a refused value comes back with its reason.
A node that drives hardware sends the device's stop when it restarts, and holds commands until a zero command arrives,
so a change of a parameter never moves the device (the board nodes of `rover_can_boards` do this). In C++ use the `LiveParameters` pattern of `rover_can_bus` (a table of name, kind and check, one apply function, one
restart function). The rule and the example are in
[docs/structure/live-parameters.md](../../../../../../docs/structure/live-parameters.md#live-parameters). In Python the
callbacks above do the same: the on-set callback is the check and the post-set callback applies.

## YAML

```yaml
/arm/joint_limiter:        # node name with namespace; at the root, the name alone
  ros__parameters:
    max_speed: 1.0         # m/s
    pid:
      kp: 2.0              # declared as "pid.kp"
```

A key the node leaves undeclared is ignored without a message. Test files against the declared names, and leave the
shared `/**` block out of that comparison: it holds names that other nodes declare.

When a script writes a params file:

- Write plain YAML with every value spelled out: use the repo's `PlainYaml` dumper (`rover_configs`), since `yaml.safe_dump` of a shared
  object writes `&id001` and `*id001`.
- Write flat keys for dotted names: `field.velocity.pwm.offset: 1`. A map under a key that holds a dot
  (`field: {velocity.pwm: {offset: 1}}`) makes the rcl parser take the prefix of the next key wrong.

## Which value wins

| Source | Order |
|---|---|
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
