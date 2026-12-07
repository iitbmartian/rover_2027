# Launch files

Every `*.launch.py` is a main file. Python format rules are in [python.md](python.md).

## What goes where

| Element | Says |
|---|---|
| File header | what starts, what must already run, example `ros2 launch` lines, parameter load order |
| `DeclareLaunchArgument` `description` | each argument, once: meaning, unit, the case it applies to |
| `generate_launch_description` | its name says it all, so it stays bare |
| Method of the launch class | one line: what it returns or refuses |
| Inline comment | why a node is remapped, respawned, delayed or given another clock |

Argument listing shows the descriptions, so the header refers to arguments only through example lines. A warning
about hardware goes in the header, and in the description of the argument that triggers it.

## Worked example

For a motor launch file. The header:

```python
"""Start the motor driver and battery monitor, with fake or real hardware.

ros2 launch rover_motor motor.launch.py domain:=mock
ros2 launch rover_motor motor.launch.py domain:=real monitor:=false

Parameters load in the order motor.yaml, the domain's file, extra_params.
"""
```

Each argument is one row of a table that creates the `DeclareLaunchArgument` instances, so its text has one home:

```python
class MotorLaunch:
    """The motor launch: its arguments and the nodes they select."""

    ARGUMENTS = (  # name, choices, description
        ("domain", ["mock", "real"], "what the motor driver talks to"),
        ("monitor", ["true", "false"], "also start the battery monitor"),
    )

    def __init__(self, settings):
        self._settings = settings  # values of config/launch.yaml

    def description(self):
        """Declare the arguments, then start what they ask for."""
        arguments = [
            DeclareLaunchArgument(
                name, default_value=self._settings.read(name), choices=choices, description=text)
            for name, choices, text in self.ARGUMENTS
        ]
        return LaunchDescription([*arguments, OpaqueFunction(function=self.setup)])

    def setup(self, context):
        """Return the nodes that the argument values ask for."""
        names = ["motor_driver"]
        if LaunchConfiguration("monitor").perform(context) == "true":
            names.append("battery_monitor")
        domain = {"domain": LaunchConfiguration("domain")}
        return [Node(package="rover_motor", executable=name, parameters=[domain]) for name in names]


def generate_launch_description():
    return MotorLaunch(LaunchSettings.of_package("rover_motor")).description()
```

`LaunchSettings` reads values as in [ros2:nodes launch](../../../../ros2/skills/nodes/references/launch.md), and
`of_package` finds the package's `config/launch.yaml`. The class follows the class rules in [python.md](python.md).

## Prove the examples

With the workspace built and sourced:

1. `ros2 launch <package> <file> --show-args` lists every argument and description. Check each example line's
   names and values against it.
2. Run each new or changed line against `mock` or the simulator, and stop it with Ctrl-C.
3. Check the load order against the `parameters=` list in the code.

Lines that start real hardware are run by a person. `./rover test <package>` runs the package's launch tests; a
line that matters gets one.
