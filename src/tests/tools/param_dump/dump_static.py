"""The static dump: the parameters each drive node gets from the launch composition, without ROS."""

import importlib.util
import os
import tempfile
import time
from pathlib import Path

from dump_merge import ParamMerger
from dump_stubs import Include, LaunchStubs, PackageMap, Recorded

TARGETS = ("mock", "gazebo", "unity", "real", "bench")
INPUTS = ("keyboard", "keyboard_terminal", "joy")  # the teleop nodes, one per input kind
LAUNCH = "src/bringup/rover_bringup/launch/mobility.launch.py"
FAKES = "src/tests/support/rover_fakes/launch/"
SAFETY = "src/controls/safety/rover_safety/launch/safety.launch.py"
TELEOP = "src/controls/teleop/rover_teleop/launch/teleop.launch.py"
HERE = ("twist_mux", "wheel_joints")  # nodes that mobility.launch.py starts itself
HANDLED = {"rover_drive_control", "rover_safety", "rover_teleop"}


class StaticDump:
    """Resolves, per target, the ordered parameter files of each drive node and merges them.

    The mobility launch plan (rover_bringup mobility.launch.py, with the mock and bench wrappers of
    rover_fakes) runs with its launch arguments at their defaults and domain set to the target. Each
    include it makes for rover_drive_control, rover_safety or rover_teleop, twist_mux and
    wheel_joints, is turned into a node with the files NodeSettings, PackageFiles and
    TeleopFiles would give it. Adapters, the simulator, robot_state_publisher and the state
    estimator are listed as `not_dumped`.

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
            from rover_node_kit.launch.node_settings import NodeSettings

            mobility, targets, domain = self._plan(target)
            inputs = self._teleop_inputs()
            for kind in INPUTS:
                context = self._context(mobility, domain, kind)
                for action in self._flatten(mobility.setup(context, targets)):
                    self._add(action, NodeSettings, inputs, nodes, skipped)
        self._remove_generated(started)
        return {
            "target": target,
            "mode": "static",
            "nodes": dict(sorted(nodes.items())),
            "not_dumped": sorted(set(skipped)),
        }

    def _plan(self, target):
        """The mobility launch module, the targets it knows and the domain argument."""
        if target == "mock":
            mock = self._load(FAKES + "mock.launch.py").MockStack()
            return mock.mobility, mock.targets, "mock"
        if target == "bench":
            bench = self._load(FAKES + "bench.launch.py").BenchStack()
            return bench.mobility, bench.targets, "real"
        mobility = self._load(LAUNCH)
        return mobility, mobility.DOMAINS, target

    def _teleop_inputs(self):
        return self._load(TELEOP).INPUTS

    def _load(self, relative):
        path = self._repo / relative
        spec = importlib.util.spec_from_file_location(f"dump_{path.stem}_{path.parent.name}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    @staticmethod
    def _context(mobility, domain, kind):
        context = {name: default for name, default, _, _ in mobility.ARGUMENTS if default}
        context.update({"domain": domain, "input": kind, "start_endpoint": "false"})
        return context

    def _flatten(self, actions):
        for action in actions:
            if type(action).__name__ == "RegisterEventHandler":
                continue  # it only watches a node that is listed beside it
            if hasattr(action, "kwargs") and "actions" in action.kwargs:
                yield from self._flatten(action.kwargs["actions"])
            else:
                yield action

    def _add(self, action, settings_class, inputs, nodes, skipped):
        if isinstance(action, Include):
            if action.package not in HANDLED:
                skipped.append(f"include {action.package} {action.launch_file}")
                return
            for name, entries in self._include_nodes(action, settings_class, inputs):
                self._merge(name, entries, nodes)
        elif isinstance(action, Recorded) and action.kwargs.get("name") in HERE:
            self._merge(action.kwargs["name"], action.kwargs["parameters"], nodes)
        elif isinstance(action, Recorded):
            skipped.append(f"node {action.kwargs.get('executable', '?')}")

    def _include_nodes(self, action, settings_class, inputs):
        """(node name, parameter entries) of every node an include of a handled package starts."""
        given = action.arguments
        settings = settings_class(
            tuple(settings_class.split(given.get("params", ""))),
            tuple(settings_class.split(given.get("late_params", ""))),
            (),
            given.get("use_sim_time", "false").lower() == "true",
        )
        if action.package == "rover_drive_control":
            from rover_drive_control.settings import PackageFiles

            names = settings_class.split(given["nodes"])
            if given.get("model") == "true":
                names.append("model_joints")
            if given.get("health") == "true":
                names.append("mobility_health")
            files = PackageFiles()
            return [(n, settings.parameters(files.parameters(n))) for n in dict.fromkeys(names)]
        if action.package == "rover_safety":
            from rover_configs import ConfigFiles

            share = self._packages.share
            own = [
                str(ConfigFiles().path("mobility/limits.yaml")),
                os.path.join(share("rover_safety"), "config", "brake.yaml"),
            ]
            return [("brake", settings.parameters(own))]
        from rover_teleop.launching.teleop_files import TeleopFiles

        executable, device = inputs[given["input"]]
        return [(executable, settings.parameters(TeleopFiles(device).list()))]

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
