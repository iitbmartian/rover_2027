"""The live dump: `ros2 param dump` of every running node, in the shape of the static dump."""

import subprocess

import yaml

ORIGIN = "live"


class LiveDump:
    """Reads the parameters of a started target from the running graph; needs ROS.

    `run` takes a command list and returns its output text; the default runs it in a shell of the
    sourced workspace. Nodes of the tooling itself (`_ros2cli_*`, `live_check`) are left out.

    Example:
        >>> LiveDump().dump("mock")["nodes"]["/estop"]["parameters"]  # doctest: +SKIP
        {'start_stopped': False, ...}
    """

    SKIPPED = ("/_ros2cli", "/live_check", "/launch_ros")

    def __init__(self, run=None):
        self._run = run or self._ros2

    def dump(self, target):
        """{"target", "mode", "nodes"}; RuntimeError when ros2 fails."""
        nodes = {}
        for name in self._run(["ros2", "node", "list"]).split():
            if name.startswith(self.SKIPPED):
                continue
            values = self._values(name)
            nodes[name] = {"parameters": values, "origins": dict.fromkeys(values, ORIGIN)}
        return {"target": target, "mode": "live", "nodes": nodes}

    def _values(self, name):
        blocks = yaml.safe_load(self._run(["ros2", "param", "dump", name])) or {}
        found = {}
        for body in blocks.values():
            self._flatten((body or {}).get("ros__parameters") or {}, "", found)
        return found

    @staticmethod
    def _flatten(tree, prefix, found):
        for key, value in tree.items():
            name = f"{prefix}.{key}" if prefix else str(key)
            if isinstance(value, dict) and value:
                LiveDump._flatten(value, name, found)
            else:
                found[name] = value

    @staticmethod
    def _ros2(command):
        done = subprocess.run(command, capture_output=True, text=True, timeout=60)
        if done.returncode:
            raise RuntimeError(f"{' '.join(command)}: {done.stderr.strip()}")
        return done.stdout
