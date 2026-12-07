# Launch files

A launch file chooses and wires, in a class. `generate_launch_description` creates it and calls it. Decisions about
robot behaviour stay in nodes.

Values the launch file needs sit in YAML, [as for a node](../../../../../../docs/structure/parameters.md#one-rule).
`config/launch.yaml` gives the arguments their starting values and the node action its settings:

```yaml
monitor: true          # start the monitor
use_sim_time: false    # use /clock
respawn_delay: 2.0     # s
```

`config/names.yaml` maps the node's [placeholders](names.md):

```yaml
battery_monitor:
  pack_voltage: power/voltage
  battery_low: power/battery_low
```

```python
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


class LaunchSettings:
    """Values of one launch YAML file. An unset one stops the launch."""

    def __init__(self, path):
        self._path = path
        with open(path, encoding="utf-8") as file:
            self._values = yaml.safe_load(file) or {}

    def read(self, name):
        value = self._values.get(name)
        if value is None:
            raise RuntimeError(f"launch value {name} is unset: set it in {self._path}")
        return value


class BatteryLaunch:
    """The battery monitor launch: its arguments and its node."""

    PLACEHOLDERS = ("pack_voltage", "battery_low")

    def __init__(self, settings, names):
        self._settings = settings
        self._names = names  # LaunchSettings of config/names.yaml

    def description(self):
        return LaunchDescription([*self._arguments(), self._monitor()])

    def _arguments(self):
        params = PathJoinSubstitution([FindPackageShare("my_robot"), "config", "battery.yaml"])
        return [
            self._switch("monitor", "start the monitor"),
            self._switch("use_sim_time", "use /clock"),
            DeclareLaunchArgument("params", default_value=params, description="parameter file"),
        ]

    def _remappings(self):
        names = self._names.read("battery_monitor")
        unset = [p for p in self.PLACEHOLDERS if not names.get(p)]
        if unset:
            raise RuntimeError(f"names {unset} of battery_monitor are unset in config/names.yaml")
        return [(p, names[p]) for p in self.PLACEHOLDERS]

    def _switch(self, name, text):
        value = str(self._settings.read(name)).lower()
        return DeclareLaunchArgument(name, default_value=value, description=text)

    def _monitor(self):
        use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
        return Node(
            package="my_robot",
            executable="battery_monitor",
            parameters=[LaunchConfiguration("params"), {"use_sim_time": use_sim_time}],
            remappings=self._remappings(),
            respawn=True,
            respawn_delay=self._settings.read("respawn_delay"),
            output="screen",
            condition=IfCondition(LaunchConfiguration("monitor")),
        )


def generate_launch_description():
    share = get_package_share_directory("my_robot")
    settings = LaunchSettings(os.path.join(share, "config", "launch.yaml"))
    names = LaunchSettings(os.path.join(share, "config", "names.yaml"))
    return BatteryLaunch(settings, names).description()
```

Install it, or `ros2 launch` cannot find it: `data_files` in `setup.py`, or
`install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})`.

## Pieces

| Need | Use |
|---|---|
| value set per run | `DeclareLaunchArgument` with a description and its value from YAML; `name:=value` on the command line |
| see the arguments | `ros2 launch <package> <file> --show-args` |
| read an argument | `LaunchConfiguration` |
| installed file path | `PathJoinSubstitution([FindPackageShare(pkg), "config", name])` |
| a typed parameter from an argument | `ParameterValue(LaunchConfiguration("x"), value_type=bool)` |
| optional node | `condition=IfCondition(...)` or `UnlessCondition` |
| another launch file | `IncludeLaunchDescription(..., launch_arguments={...}.items())` (unverified) |
| namespace a group | `GroupAction([PushRosNamespace("left"), ...])` (unverified) |
| logic on an argument's text | `OpaqueFunction(function=self.setup)`, a method of the launch class |
| restart a crashed node | `respawn=True`, with `respawn_delay` from YAML |
| names | `remappings` built from `config/names.yaml` ([names](names.md)) |

An included file shares the parent's launch configurations. Pass what the child needs and give child arguments
distinct names.

Respawn a node only when starting again is safe: a driver that arms itself on start stays down.

## Stop everything when an essential node exits

```python
class DriveLaunch:
    def _stop_all_when_exits(self, driver):
        return RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=[EmitEvent(event=Shutdown(reason="driver exited"))]))
```

`RegisterEventHandler` and `EmitEvent` come from `launch.actions`, `OnProcessExit` from `launch.event_handlers`,
`Shutdown` from `launch.events`. Other handlers: `OnProcessStart`, `OnProcessIO`, `OnExecutionComplete`,
`OnShutdown`.

## Parameters from launch

`parameters=` takes files and dictionaries; a later entry wins. The exception with `/**` blocks is in
[parameters](parameters.md#which-value-wins).

## Large systems

Each package launches its own nodes. A bringup package includes those files, with one short top-level file per
machine and one for simulation that hold the commonly changed arguments. Composable and lifecycle actions are in
[lifecycle-composition](lifecycle-composition.md).

## Faults

| Symptom | Check |
|---|---|
| file or package not found | install rule, rebuild, source the workspace |
| parameter type refused for `true` or a number | wrap in `ParameterValue` with `value_type` |
| YAML values ignored | top key equals the node name, with namespace |

## Sources

- [Using substitutions](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Using-Substitutions.html)
- [Using event handlers](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Using-Event-Handlers.html)
- [Managing large projects](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Using-ROS2-Launch-For-Large-Projects.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
