"""The launch arguments that let a composing launch file steer the nodes of a package launch file.

A package launch file starts its own nodes with their own settings. The launch file that composes
the stack (rover_bringup) decides the rest through four arguments, which every such file declares:

params       files, separated by commas, loaded after the node's own files and before the clock
late_params  files loaded after the clock, for a value that has to beat it
names        a YAML file `names: {name in the code: name to use}`, renaming topics and services,
             over the renames of configs/mobility/names.yaml
use_sim_time true or false, the node's clock

A node's parameters are then [own files, *params, {use_sim_time}, *late_params]. The launch files
are started one by one, so each of them reads configs/mobility/names.yaml itself: a topic renamed
there has the same name in the controls, the joints, the teleop and the brake.
"""

from dataclasses import dataclass

import yaml
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from rover_configs import ConfigFiles

NAMES = "mobility/names.yaml"  # below configs/: the renames of every machine


@dataclass(frozen=True)
class NodeSettings:
    """What the four arguments say, read once the launch runs.

    Example:
        def start(context):
            settings = NodeSettings.read(context)
            return [Node(..., parameters=settings.parameters(own), remappings=settings.renames)]

        LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=start)])
    """

    params: tuple = ()
    late_params: tuple = ()
    renames: tuple = ()  # of (name in the code, name to use)
    use_sim_time: bool = False

    @staticmethod
    def arguments(use_sim_time="false"):
        """The four DeclareLaunchArgument actions."""
        texts = [
            ("params", "", "parameter files, separated by commas, loaded after the node's own"),
            ("late_params", "", "parameter files, separated by commas, loaded after the clock"),
            ("names", "", "YAML file `names: {old: new}` that renames topics and services"),
            ("use_sim_time", use_sim_time, "true: the node runs on /clock"),
        ]
        return [
            DeclareLaunchArgument(name, default_value=value, description=text)
            for name, value, text in texts
        ]

    @classmethod
    def read(cls, context):
        """The settings of the arguments in `context`; RuntimeError for a clock that is no flag."""

        def value(name):
            return LaunchConfiguration(name).perform(context)

        clock = value("use_sim_time").lower()
        if clock not in ("true", "false"):
            raise RuntimeError(f"use_sim_time must be true or false, got '{clock}'")
        return cls(
            tuple(cls.split(value("params"))),
            tuple(cls.split(value("late_params"))),
            tuple(cls.all_renames(value("names"))),
            clock == "true",
        )

    @staticmethod
    def split(text):
        """The names in a comma separated list, without blanks."""
        return [word.strip() for word in text.split(",") if word.strip()]

    @classmethod
    def all_renames(cls, path):
        """The renames of configs/mobility/names.yaml, those of the names file `path` winning."""
        shared = dict(cls.renames_of(str(ConfigFiles().path(NAMES))))
        return list({**shared, **dict(cls.renames_of(path))}.items())

    @staticmethod
    def refuse_unknown_names(path):
        """RuntimeError for a names file `path` with a name that configs/mobility/names.yaml does
        not have: it would rename nothing. No file: nothing to check."""
        if not path:
            return
        with open(path, encoding="utf-8") as file:
            given = yaml.safe_load(file)["names"]
        with open(ConfigFiles().path(NAMES), encoding="utf-8") as file:
            known = yaml.safe_load(file)["names"]
        unknown = sorted(set(given) - set(known))
        if unknown:
            raise RuntimeError(f"{path}: not a name of the drive stack: {', '.join(unknown)}")

    @staticmethod
    def renames_of(path):
        """(old, new) pairs of a names file, the ones that change something; none for no file."""
        if not path:
            return []
        with open(path, encoding="utf-8") as file:
            names = yaml.safe_load(file)["names"]
        return [(old, new) for old, new in names.items() if old != new]

    def parameters(self, own=()):
        """The parameter entries of a node whose own files are `own`."""
        return [*own, *self.params, {"use_sim_time": self.use_sim_time}, *self.late_params]
