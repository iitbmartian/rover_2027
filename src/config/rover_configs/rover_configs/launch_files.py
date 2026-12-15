"""The parameter files a launch file gives the CAN nodes: their own settings, then configs/.

A driver and a manager run per bus. Each takes the settings block of can_bus or can_manager under
its own node name, then its file of share/rover_configs/ros. Each manager writes its log into a
subfolder named after its bus, so the logs stay apart.
"""

import atexit
import tempfile
from pathlib import Path

import yaml

from rover_configs.config_files import ConfigFiles
from rover_configs.loader import PACKAGE, ConfigLoader
from rover_configs.plain_yaml import PlainYaml

# The launch argument that names a settings file of configs/can, and the file it takes when empty.
CAN_SETTINGS = {
    "topics": "names",
    "can_params": "driver",
    "manager_params": "manager",
    "supervisor_params": "supervisor",
    "aggregator_params": "aggregator",
}


class LaunchFiles:
    """Parameter files of the nodes, for launch files.

    Args:
        config: a RoverConfig; default: the installed one.
        folder: the folder of the node files; default: share/rover_configs/ros.

    Example:
        >>> files = LaunchFiles()  # doctest: +SKIP
        >>> [b.driver for b in files.buses()]  # doctest: +SKIP
        ['can_bus_can0', 'can_bus_can1']
        >>> files.node("shoulder_actuator")  # doctest: +SKIP
        '/opt/.../share/rover_configs/ros/shoulder_actuator.yaml'
    """

    def __init__(self, config=None, folder=None):
        self._config = config or ConfigLoader().load()
        self._folder = Path(folder) if folder else self._installed()

    @property
    def config(self):
        """The RoverConfig these files were built from."""
        return self._config

    @staticmethod
    def can_file(argument):
        """The file of configs/can that the launch argument `argument` names when it is left empty;
        KeyError for an argument that names none."""
        return str(ConfigFiles().path(f"can/{CAN_SETTINGS[argument]}.yaml"))

    @staticmethod
    def can_launch():
        """{respawn_delay, container}: the values of can.launch.py, from configs/can/launch.yaml."""
        path = ConfigFiles().path("can/launch.yaml")
        return dict(yaml.safe_load(path.read_text(encoding="utf-8")))

    @staticmethod
    def node_of(settings_file):
        """The node a settings file is for: its one top-level block, as in `can_supervisor.yaml`."""
        blocks = yaml.safe_load(Path(settings_file).read_text(encoding="utf-8"))
        if len(blocks) != 1:
            found = list(blocks)
            raise ValueError(f"{settings_file}: expected the block of one node, found {found}")
        return next(iter(blocks))

    def buses(self, names=()):
        """The buses with boards, or those named; ValueError for a name without boards."""
        used = [b for b in self._config.buses if self._config.nodes_on(b.name)]
        if not names:
            return used
        unknown = set(names) - {b.name for b in used}
        if unknown:
            raise ValueError(f"no boards on bus {', '.join(sorted(unknown))}")
        return [b for b in used if b.name in names]

    def boards(self):
        """Every board of configs/can/boards.yaml, with its class_name and bus."""
        return tuple(self._config.nodes)

    def nodes_on(self, bus):
        """The boards of one bus."""
        return self._config.nodes_on(bus)

    def node(self, name):
        """The configs file of a node; FileNotFoundError when the build wrote none."""
        path = self._folder / f"{name}.yaml"
        if not path.is_file():
            raise FileNotFoundError(f"{path}: build rover_configs, or {name} has no board")
        return str(path)

    def driver(self, bus, settings):
        """[settings, configs] files of the driver of `bus`; `settings`: configs/can/driver.yaml."""
        return [self._renamed(settings, "can_bus", bus.driver), self.node(bus.driver)]

    def manager(self, bus, settings):
        """[settings, configs] manager files of `bus`; `settings`: configs/can/manager.yaml."""
        return [
            self._renamed(settings, "can_manager", bus.manager, bus.name),
            self.node(bus.manager),
        ]

    @staticmethod
    def override(name, values, prefix="override"):
        """A parameter file with `values` under the node `name`: a block of the node's own name is
        the one that beats the settings files of a separate process. The file is removed when the
        launching process ends."""
        return LaunchFiles.temporary(prefix, {name: {"ros__parameters": values}})

    @staticmethod
    def _installed():
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory(PACKAGE)) / "ros"

    @staticmethod
    def _renamed(settings, block, name, log_subfolder=None):
        if name == block and log_subfolder is None:
            return str(settings)
        values = dict(yaml.safe_load(Path(settings).read_text())[block]["ros__parameters"])
        if log_subfolder and values.get("log_dir"):
            values["log_dir"] = f"{values['log_dir']}/{log_subfolder}"
        return LaunchFiles.temporary(name, {name: {"ros__parameters": values}})

    @staticmethod
    def temporary(prefix, content):
        """A YAML file of `content` that stays until the launching process exits: the nodes read it
        after the launch description is built, so it cannot be removed earlier."""
        with tempfile.NamedTemporaryFile(
            "w", prefix=f"{prefix}_", suffix=".yaml", delete=False
        ) as f:
            yaml.dump(content, f, Dumper=PlainYaml)
        atexit.register(Path(f.name).unlink, missing_ok=True)
        return f.name
