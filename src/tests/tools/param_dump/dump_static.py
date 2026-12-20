"""The static dump: the parameters each drive node gets from the launch composition, without ROS."""

import importlib.util
import tempfile
import time
from pathlib import Path

from dump_merge import ParamMerger
from dump_stubs import Include, LaunchStubs, PackageMap

TARGETS = ("mock", "gazebo", "unity", "real", "bench")
INPUTS = ("keyboard", "keyboard_terminal", "joy")  # the teleop nodes, one per input kind
LAUNCH = "src/bringup/rover_bringup/launch/mobility.launch.py"
FAKES = "src/tests/support/rover_fakes/launch/"
TELEOP = "src/controls/teleop/rover_teleop/launch/teleop.launch.py"
JOINTS = "src/hardware/joints/rover_joints/launch/joints.launch.py"
OWN_JOINTS = ("real", "bench")  # the targets with wheel_joints in the place of an adapter


class StaticDump:
    """Resolves, per target, the ordered parameter files of each drive node and merges them.

    The launch files of the rover run with their arguments at their defaults and the target's own
    settings file: mobility.launch.py for the controls, rover_teleop teleop.launch.py once for each
    input (the brake with it) and, on the real rover and the bench, rover_joints joints.launch.py.
    The nodes they start are merged from the files they would be given. What the mobility launch
    includes (adapters, robot_state_publisher) is listed as `not_dumped`.

    Example:
        >>> result = StaticDump(Path("E:/rover_2027")).dump("real")
        >>> result["nodes"]["/brake"]["parameters"]["use_sim_time"]
        False
    """

    def __init__(self, repo):
        self._repo = Path(repo).resolve()
        self._packages = PackageMap(self._repo)

    def dump(self, target):
        """{"target", "mode", "nodes", "not_dumped"}; ValueError for an unknown target."""
        if target not in TARGETS:
            raise ValueError(f"unknown target {target}, use one of {', '.join(TARGETS)}")
        nodes, skipped, started = {}, [], time.time() - 1
        with LaunchStubs(self._packages):
            launch, option = self._plan(target)
            context = {}
            for argument in launch.arguments():
                context[argument.args[0]] = argument.kwargs["default_value"]
            context["parameters"] = option
            actions = [*launch.setup(context)]
            settings = launch.settings_file(option)
            teleop = self._load(TELEOP).TeleopLaunch()
            for kind in INPUTS:
                actions += teleop._start(self._package_context(settings, input=kind, brake="true"))
            if target in OWN_JOINTS:
                joints = self._load(JOINTS).JointsLaunch()
                actions += joints._start(self._package_context(""))
            for action in actions:
                self._add(action, nodes, skipped)
        self._remove_generated(started)
        return {
            "target": target,
            "mode": "static",
            "nodes": dict(sorted(nodes.items())),
            "not_dumped": sorted(set(skipped)),
        }

    @staticmethod
    def _package_context(settings, **given):
        """The arguments of a launch file that takes NodeSettings, with one settings file."""
        return {"params": settings, "use_sim_time": "false", **given}

    def _plan(self, target):
        """The mobility launch of the target and the option of its parameters argument."""
        if target == "mock":
            return self._load(FAKES + "mock.launch.py").MockStack().launch, "mock"
        if target == "bench":
            return self._load(FAKES + "bench.launch.py").BenchStack().launch, "hardware"
        mobility = self._load(LAUNCH).MobilityLaunch()
        return mobility, "hardware" if target == "real" else target

    def _load(self, relative):
        path = self._repo / relative
        spec = importlib.util.spec_from_file_location(f"dump_{path.stem}_{path.parent.name}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def _add(self, action, nodes, skipped):
        if isinstance(action, Include):
            skipped.append(f"include {action.package} {action.launch_file}")
        elif "name" in action.kwargs:
            self._merge(action.kwargs["name"], action.kwargs["parameters"], nodes)
        # anything else only watches a node that is listed beside it

    def _merge(self, name, entries, nodes):
        entries = [e for e in entries if e != ""]
        merger = ParamMerger(self._label)
        merged = merger.merge(name, entries)
        nodes["/" + name] = {
            "parameters": {k: v["value"] for k, v in sorted(merged.items())},
            "origins": {k: v["origin"] for k, v in sorted(merged.items())},
            "files": [self._label(e) for e in entries if isinstance(e, str)],
        }

    @staticmethod
    def _remove_generated(since):
        """Delete the temp files the launch plan wrote (override and names files) in this run."""
        for path in Path(tempfile.gettempdir()).glob("mobility_*.yaml"):
            if path.stat().st_mtime >= since:
                path.unlink(missing_ok=True)

    def _label(self, path):
        """The file as a path under the repository, or the name of the launch file that wrote it."""
        resolved = Path(path).resolve()
        if resolved.is_relative_to(self._repo):
            return resolved.relative_to(self._repo).as_posix()
        return "generated by mobility.launch.py"
