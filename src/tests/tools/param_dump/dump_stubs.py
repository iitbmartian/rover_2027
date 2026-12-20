"""Stand-ins for the ROS launch modules, so launch files and their plain classes load without ROS.

The launch files build their nodes from plain classes (NodeSettings, PackageFiles, TeleopFiles).
Those need `launch`, `launch_ros` and `ament_index_python` only to name their types. Inside
`LaunchStubs` those modules are recorders: a Node, an include or a group keeps what it was given.
`get_package_share_directory` answers with the source folder of the package, which holds the same
config/ files the install copies.
"""

import os
import re
import sys
import types
from pathlib import Path

PRUNED = {".git", "node_modules", "__pycache__", "install", "build", "log", "project"}


class PackageMap:
    """Package name -> source folder, found by the package.xml files under src/.

    Example:
        >>> PackageMap(Path("E:/rover_2027")).share("rover_teleop")
        'E:/rover_2027/src/controls/teleop/rover_teleop'
    """

    def __init__(self, repo):
        self._folders = {}
        for root, dirs, files in os.walk(Path(repo) / "src"):
            dirs[:] = [d for d in dirs if d not in PRUNED]
            if "package.xml" in files:
                text = (Path(root) / "package.xml").read_text(encoding="utf-8")
                found = re.search(r"<name>\s*([\w-]+)\s*</name>", text)
                if found:
                    self._folders.setdefault(found.group(1), Path(root))

    def share(self, package):
        """The source folder of a package; PackageNotFoundError-like KeyError for an unknown one."""
        if package not in self._folders:
            raise KeyError(f"package {package} is not under src/")
        return str(self._folders[package])

    def folders(self):
        return dict(self._folders)


class Recorded:
    """Keeps the arguments of an action, whatever they are."""

    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs

    def __getattr__(self, name):
        try:
            return self.__dict__["kwargs"][name]
        except KeyError:
            raise AttributeError(name) from None


class Substitution(Recorded):
    """LaunchConfiguration and the other substitutions; perform answers from a dict context."""

    def perform(self, context):
        return str(context.get(self.args[0], "")) if self.args else ""


class Source(Recorded):
    """PythonLaunchDescriptionSource: the path of the launch file."""

    @property
    def path(self):
        return self.args[0]


class Include(Recorded):
    """IncludeLaunchDescription: the file and its launch arguments."""

    @property
    def package(self):
        return Path(self.args[0].path).parts[-3]

    @property
    def launch_file(self):
        return Path(self.args[0].path).name

    @property
    def arguments(self):
        return {name: str(value) for name, value in self.kwargs.get("launch_arguments", ())}


STOOD_IN = ("launch", "launch_ros", "ament_index_python")


class LaunchStubs:
    """Makes `launch`, `launch_ros` and `ament_index_python` importable; leaving undoes it.

    Example:
        >>> with LaunchStubs(PackageMap(repo)):
        ...     import rover_drive_control.settings
    """

    def __init__(self, packages):
        self._packages = packages
        self._saved_modules = {}
        self._saved_path = []

    def __enter__(self):
        self._saved_modules = dict(sys.modules)
        self._saved_path = list(sys.path)
        # what is loaded already holds the real modules: the stand-ins start without it
        hidden = {*STOOD_IN, *self._packages.folders()}
        for name in self._saved_modules:
            if name.split(".")[0] in hidden:
                del sys.modules[name]
        self._install()
        for package, folder in self._packages.folders().items():
            if (Path(folder) / package / "__init__.py").is_file():
                sys.path.insert(0, str(folder))
        return self

    def __exit__(self, *exc):
        for name in set(sys.modules) - set(self._saved_modules):
            del sys.modules[name]
        sys.modules.update(self._saved_modules)  # the real ones that a stand-in replaced
        sys.path[:] = self._saved_path

    def _install(self):
        packages = self._packages

        def add(name, **members):
            module = types.ModuleType(name)
            module.__dict__.update(members)
            sys.modules[name] = module

        recorder = lambda name: type(name, (Recorded,), {})  # noqa: E731
        action_names = ("DeclareLaunchArgument", "GroupAction", "OpaqueFunction", "SetRemap")
        action_names += ("RegisterEventHandler", "TimerAction")
        add("ament_index_python")
        add("ament_index_python.packages", get_package_share_directory=packages.share)
        add("launch", LaunchDescription=recorder("LaunchDescription"))
        add(
            "launch.actions",
            IncludeLaunchDescription=Include,
            **{n: recorder(n) for n in action_names},
        )
        add("launch.event_handlers", OnProcessExit=recorder("OnProcessExit"))
        add("launch.launch_description_sources", PythonLaunchDescriptionSource=Source)
        add(
            "launch.substitutions",
            LaunchConfiguration=Substitution,
            Command=Substitution,
            PathJoinSubstitution=Substitution,
        )
        add("launch_ros")
        add("launch_ros.actions", Node=recorder("Node"), SetRemap=recorder("SetRemap"))
        add("launch_ros.parameter_descriptions", ParameterValue=recorder("ParameterValue"))
        add("launch_ros.substitutions", FindPackageShare=Substitution)
