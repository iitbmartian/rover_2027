# Launch files

A launch file chooses and wires, in a class. `generate_launch_description` creates it and calls it. Decisions about
robot behaviour stay in nodes.

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


class BatteryLaunch:
    """The battery monitor launch: its arguments and its node."""

    def description(self):
        return LaunchDescription([*self._arguments(), self._monitor()])

    def _arguments(self):
        params = PathJoinSubstitution([FindPackageShare("my_robot"), "config", "battery.yaml"])
        return [
            DeclareLaunchArgument("monitor", default_value="true", description="start the monitor"),
            DeclareLaunchArgument("use_sim_time", default_value="false", description="use /clock"),
            DeclareLaunchArgument("params", default_value=params, description="parameter file"),
        ]

    def _monitor(self):
        use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
        return Node(
            package="my_robot",
            executable="battery_monitor",
            parameters=[LaunchConfiguration("params"), {"use_sim_time": use_sim_time}],
            remappings=[("battery/voltage", "power/voltage")],
            respawn=True,
            respawn_delay=2.0,
            output="screen",
            condition=IfCondition(LaunchConfiguration("monitor")),
        )


def generate_launch_description():
    return BatteryLaunch().description()
```

Install it, or `ros2 launch` cannot find it: `data_files` in `setup.py`, or
`install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})`.

## Pieces

| Need | Use |
|---|---|
| value set per run | `DeclareLaunchArgument` with default and description; `name:=value` on the command line |
| see the arguments | `ros2 launch <package> <file> --show-args` |
| read an argument | `LaunchConfiguration` |
| installed file path | `PathJoinSubstitution([FindPackageShare(pkg), "config", name])` |
| a typed parameter from an argument | `ParameterValue(LaunchConfiguration("x"), value_type=bool)` |
| optional node | `condition=IfCondition(...)` or `UnlessCondition` |
| another launch file | `IncludeLaunchDescription(..., launch_arguments={...}.items())` (unverified) |
| namespace a group | `GroupAction([PushRosNamespace("left"), ...])` (unverified) |
| logic on an argument's text | `OpaqueFunction(function=self.setup)`, a method of the launch class |
| restart a crashed node | `respawn=True, respawn_delay=2.0` |
| names | `remappings=[("battery/voltage", "power/voltage")]` |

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
