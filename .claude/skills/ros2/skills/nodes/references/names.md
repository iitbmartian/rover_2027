# Names and delivery settings from YAML

Topic, service and action names and QoS settings are data
([one rule](../../../../../../docs/structure/parameters.md#one-rule)).

| Where | Holds |
|---|---|
| node | a placeholder: a [meaningful](#choose-a-placeholder) relative name for what flows through it |
| `config/names.yaml` | for each node, the exact name behind each placeholder |
| the node's parameter file | QoS depth, reliability and durability of each placeholder, and every other value |
| launch class | reads the names, builds the remappings, passes the parameter file, and stops on an unset name |

Start such a node through its launch file: `ros2 run` alone leaves the placeholders as the names.

## One names file

All names of a package sit in one file (`configs/can/names.yaml` for `rover_can_bus`) and code holds only the placeholders. Each node
has its own block (`can_bus_can0`, `can_manager_can1`, `wheel_sensor`). Every launch loads the names file before the node's settings
file. A name that two nodes share stands in both blocks, and a test compares them. The topics of a board
(`can/<board>/rx`, `tx` and `hw/<board>/health`) are the one exception: `defaults.topics` of `configs/can/boards.yaml` names them,
and `rover_configs` writes them into each node's file.

## Choose a placeholder

A placeholder says what flows through it, in the node's own terms, and follows
[naming](../../../../write/skills/content/references/naming.md).

| Good | Weak |
|---|---|
| `velocity_command` | `cmd_out` |
| `wheel_states` | `input_1` |
| `battery_status` | `topic_a` |
| `set_motor_enable` | `data` |

## Example

`config/names.yaml`:

```yaml
overheat_alarm:
  motor_temperature: motor/temperature
  overheat_alarm: motor/overheat
  reset_overheat_alarm: motor/overheat_reset
```

`config/overheat.yaml`:

```yaml
overheat_alarm:
  ros__parameters:
    limit: 70.0  # degC
    qos:
      motor_temperature: {depth: 5, reliability: best_effort, durability: volatile}
      overheat_alarm: {depth: 1, reliability: reliable, durability: transient_local}
```

`overheat_alarm_node.py`, with `RequiredParameters` from
[python-node](python-node.md#required-parameters-paramspy):

```python
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger

from my_robot.params import RequiredParameters


class OverheatAlarmNode(Node):
    """Latches an alarm when the motor temperature passes the limit, until reset."""

    def __init__(self):
        super().__init__("overheat_alarm")
        required = RequiredParameters(self, "config/overheat.yaml")
        self._limit = required.read("limit", Parameter.Type.DOUBLE, read_only=True)
        self._pub = self.create_publisher(Bool, "overheat_alarm", required.qos("overheat_alarm"))
        self.create_subscription(
            Float32, "motor_temperature", self.on_temperature, required.qos("motor_temperature"))
        self.create_service(Trigger, "reset_overheat_alarm", self.on_reset)

    def on_temperature(self, msg):
        if not msg.data <= self._limit:  # NaN raises the alarm
            self._pub.publish(Bool(data=True))

    def on_reset(self, request, response):
        self._pub.publish(Bool(data=False))
        response.success = True
        return response


class OverheatAlarmProgram:
    def run(self):
        rclpy.init()
        rclpy.spin(OverheatAlarmNode())


def main():
    OverheatAlarmProgram().run()


if __name__ == "__main__":
    main()
```

`overheat.launch.py`:

```python
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


class OverheatLaunch:
    """Starts the alarm with its names and values from one config folder."""

    PLACEHOLDERS = ("motor_temperature", "overheat_alarm", "reset_overheat_alarm")

    def __init__(self, config_dir):
        self._config_dir = config_dir

    def description(self):
        return LaunchDescription([Node(
            package="my_robot", executable="overheat_alarm", name="overheat_alarm",
            parameters=[os.path.join(self._config_dir, "overheat.yaml")],
            remappings=self._remappings("overheat_alarm"), output="screen",
        )])

    def _remappings(self, node):
        path = os.path.join(self._config_dir, "names.yaml")
        with open(path, encoding="utf-8") as file:
            names = (yaml.safe_load(file) or {}).get(node) or {}
        unset = [p for p in self.PLACEHOLDERS if not names.get(p)]
        if unset:
            raise RuntimeError(f"names {unset} of {node} are unset: set them in {path}")
        return [(p, names[p]) for p in self.PLACEHOLDERS]


def generate_launch_description():
    share = get_package_share_directory("my_robot")
    return OverheatLaunch(os.path.join(share, "config")).description()
```

Run on Jazzy: the topics and the service appeared under the names in `names.yaml`.

## Actions

An action takes one remapping of its placeholder, which moves its services and topics together (run on Jazzy with
rclpy).

## Agreement with `contract.yaml`

`names.yaml` and the parameter files set what runs. `contract.yaml` records the same exact names, types and QoS for
review. The package's contract test starts the nodes through the launch file with those config files and calls
`contract_problems`, so a difference fails the test. Change the YAML and the contract in one commit. Discovery
leaves out queue depth, so a test compares each contract depth with the parameter file.

### `*` in a contract name

When one thing exists per board, bus, wheel or computer, write one entry with `*` instead of one entry each
(`can/*/tx`, `can_bus_*/set_boards`, `hw/*/command`, `health/computers/*`). List the boards of a bus with `can/*/tx`,
not with one entry per board. A contract is general: it holds names, types, QoS and the owner (`by`), one
entry for each family (`can/can0/health` and `can/can1/health` are `can/*/health`). A `note:` says what the name and
type leave open; rates, rover names and details of other packages live in the YAML files and the README. The exact
name of each instance is in `names.yaml` or the parameter files.

- `contract_check`, `wiring_check`, `interface_check`, `frame_check` and `contract_problems` read `*` through one class,
  `NamePattern` (`rover_test_utils/name_pattern.py`), so every check agrees on what a pattern matches.
- `*` stands for one name segment and never crosses a `/`. Write it as a whole segment (`can/*/tx`) or at the start
  or end of a segment (`can_bus_*/set_boards`, `*_actuator`). A name that is only `*`, a `**`, or a `*` in the
  middle of a segment (`a*b`) fails `contract_check`.
- Keep an entry exact when the name is one fixed topic (`can/status`).
- A pattern entry is met when at least one live name matches it with the contract's type and QoS. The test reports
  the pattern and the names it matched.
- `wiring_check` counts a subscribed name as published when any publisher's name could be the same name, so
  `can/*/tx` and `can/fr/tx` need one type. A `source:` or `gap:` on a name that a pattern publisher covers is stale.
- `by:` takes one group, a list (`by: [fr, fl]`) or `"*"` for every group.
