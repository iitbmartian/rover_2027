"""Settings of the rover command, read from tools/config.yaml into frozen dataclasses."""

import sys
from collections.abc import Mapping
from dataclasses import dataclass, fields, is_dataclass
from pathlib import Path
from types import MappingProxyType

try:
    import yaml
except ImportError:
    sys.exit("PyYAML is missing: sudo apt-get install python3-yaml, or py -3 -m pip install pyyaml")


class SettingsError(Exception):
    """config.yaml lacks a value or holds one of the wrong kind."""


@dataclass(frozen=True)
class Ros:
    distro: str
    setup_script: str
    workspace_script: str
    install_help: str

    def __post_init__(self):
        for name in ("setup_script", "install_help"):
            object.__setattr__(self, name, getattr(self, name).format(distro=self.distro))


@dataclass(frozen=True)
class Paths:
    source: str
    tests: str
    third_party: str
    deps: str
    results: str
    lint: str
    run_layer: str
    gtest: str
    coverage_check: str
    runner_manifest: str
    launcher: str
    container: str


@dataclass(frozen=True)
class Container:
    host_variable: str


@dataclass(frozen=True)
class Setup:
    apt: tuple
    developer_apt: tuple
    rosdep_list: str
    link_dir: str


@dataclass(frozen=True)
class Create:
    groups: tuple
    license: str
    maintainer: str
    maintainer_email: str
    description: str


@dataclass(frozen=True)
class Build:
    options: tuple
    test_runner: str


@dataclass(frozen=True)
class Check:
    hooks: str
    rules: tuple


@dataclass(frozen=True)
class Test:
    layers: tuple
    package_layers: tuple
    gtest_layers: tuple
    colcon_packages: tuple
    coverage_layers: tuple
    coverage_base: str
    report: str
    report_not_run: Mapping


@dataclass(frozen=True)
class Sim:
    package: str
    launch: str
    autonomy_launch: str
    default_world: str
    window_arguments: tuple
    autonomy_window_arguments: tuple


@dataclass(frozen=True)
class Can:
    package: str
    executable: str
    doctor: str  # the executable of the checklist
    actions: tuple
    configs: str
    topics: str


@dataclass(frozen=True)
class Shortcuts:
    commands: Mapping


@dataclass(frozen=True)
class Launch:
    targets: Mapping


@dataclass(frozen=True)
class Bag:
    folder: str
    record_options: tuple
    record_all: tuple
    play_options: tuple


@dataclass(frozen=True)
class Stack:
    script: str  # starts, stops and records the stack of the rover computer
    actions: tuple
    joy_package: str
    joy_launch: str
    joy_files: tuple  # parameter files of the joystick, below the repository


@dataclass(frozen=True)
class Params:
    script: str  # sends the values of the YAML files to the running nodes


@dataclass(frozen=True)
class Up:
    script: str  # the laptop's server, which reads the table below by itself
    server: Mapping


@dataclass(frozen=True)
class Processes:
    processes: str  # the processes, their launch files and nodes
    computers: str  # the computers and the processes each runs
    addresses: str  # their addresses, a file of this person outside git, from the home folder
    state: str  # pid files, logs and the lock of the processes started here, from the home folder


@dataclass(frozen=True)
class PanelSettings:
    venv: str  # python environment of the panel, from the home folder; made by rover setup
    packages: tuple  # what setup installs into it, versions pinned
    theme: str  # the colours the panel starts with
    dashboard: str  # the dashboard's settings: the panel reads the same topic names
    sets: Mapping  # the processes each set of the Overview starts: full, bench
    joystick: str  # the process that is the joystick


@dataclass(frozen=True)
class Settings:
    """Every value of the command.

    Example:
        >>> Settings.load(repo / "tools" / "config.yaml").ros.distro
        'jazzy'
    """

    ros: Ros
    paths: Paths
    container: Container
    setup: Setup
    create: Create
    build: Build
    check: Check
    test: Test
    sim: Sim
    can: Can
    shortcuts: Shortcuts
    launch: Launch
    bag: Bag
    stack: Stack
    up: Up
    params: Params
    processes: Processes
    panel: PanelSettings

    @classmethod
    def load(cls, path: Path):
        if not path.is_file():
            raise SettingsError(f"{path} is missing")
        return SectionReader(cls).read(yaml.safe_load(path.read_text(encoding="utf-8")))


class SectionReader:
    """Builds a settings dataclass from its block of the file."""

    KINDS = {str: (str, "text"), tuple: (list, "a list"), Mapping: (dict, "a table")}

    def __init__(self, section, prefix=""):
        self._section = section
        self._prefix = prefix

    def read(self, data):
        data = data if isinstance(data, dict) else {}
        wanted = fields(self._section)
        return self._section(**{f.name: self._value(f, data.get(f.name)) for f in wanted})

    def _value(self, field, raw):
        path, kind = f"{self._prefix}{field.name}", field.type
        if raw is None or raw == "":
            raise SettingsError(f"{path} is missing in tools/config.yaml")
        if is_dataclass(kind):
            return SectionReader(kind, f"{path}.").read(raw)
        expected, words = self.KINDS[kind]
        if not isinstance(raw, expected):
            raise SettingsError(f"{path} must be {words} in tools/config.yaml")
        if kind is Mapping:
            table = {k: tuple(v) if isinstance(v, list) else v for k, v in raw.items()}
            return MappingProxyType(table)
        return kind(raw)
