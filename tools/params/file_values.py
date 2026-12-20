"""What each node gets from the YAML files of this checkout, as the launch composes them. No ROS."""

import json
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/tests/tools/param_dump"))
from dump_merge import ParamMerger

NODES = Path(__file__).with_name("nodes.yaml")
DUMP = "src/tests/tools/param_dump/param_dump.py"
# values compiled into the boards or used while a bus starts: no node takes them from a file save
NOT_LIVE = (
    ("configs/can/boards.yaml", "the boards need a flash and the stack a restart"),
    ("configs/can/buses.yaml", "run `rover up --setup` and restart the stack"),
    ("configs/can/", "restart the stack"),
    ("configs/mobility/names.yaml", "restart the stack"),
)


class FilesError(Exception):
    """The files cannot be used as they are; the text is for a person."""


@dataclass(frozen=True)
class FileValue:
    """One parameter of one node and the file that decides it.

    Example:
        FileValue(2.5, "configs/mobility/parameters/hardware.yaml")
    """

    value: object
    origin: str


class FileValues:
    """Reads the files of one target.

    The merge runs in a process of its own, with the launch files themselves, so the order of the
    files and the rule that a target may only lower a limit hold here as they do at a start.

    Example:
        FileValues(repo, "real").read()["wheel_controller"]["steer.kp"].value  # 2.5
    """

    def __init__(self, repo, target, nodes=None, run=subprocess.run):
        """nodes: what nodes.yaml holds, the nodes that the dump of the drive stack leaves out."""
        self._repo, self._target, self._run = Path(repo), target, run
        nodes = nodes or yaml.safe_load(NODES.read_text(encoding="utf-8"))
        self._more_nodes, self._same_as = nodes["more_nodes"], nodes["same_as"]
        self.files = {}  # node -> its files in the order they load, once read

    def read(self):
        """{node: {parameter: FileValue}}; FilesError when a file cannot be read or is refused."""
        with tempfile.TemporaryDirectory(prefix="rover_params_") as folder:
            command = [sys.executable, str(self._repo / DUMP), "static"]
            command += ["--out", folder, "--targets", self._target]
            done = self._run(command, capture_output=True, text=True, cwd=self._repo)
            if done.returncode:
                raise FilesError(self._reason(done.stderr))
            found = json.loads((Path(folder) / f"{self._target}.json").read_text(encoding="utf-8"))
        self.files = {name.lstrip("/"): node["files"] for name, node in found["nodes"].items()}
        values = {
            name.lstrip("/"): {
                key: FileValue(value, node["origins"][key])
                for key, value in node["parameters"].items()
            }
            for name, node in found["nodes"].items()
        }
        values.update(self._more())
        for node, other in self._same_as.items():
            values[node], self.files[node] = values[other], self.files[other]
        return values

    def _more(self):
        """The nodes that the dump of the drive stack leaves out."""
        out = {}
        for node, files in self._more_nodes.items():
            try:
                merged = ParamMerger().merge(node, [str(self._repo / f) for f in files])
            except (OSError, yaml.YAMLError) as error:
                raise FilesError(f"{node}: {' '.join(str(error).split())}") from None
            base = f"{self._repo}/"
            out[node] = {
                k: FileValue(v["value"], v["origin"].removeprefix(base)) for k, v in merged.items()
            }
            self.files[node] = list(files)
        return out

    @staticmethod
    def _reason(stderr):
        """The error without its traceback. A YAML error spans lines: where it is comes last."""
        lines = [line.strip() for line in stderr.strip().splitlines()]
        yaml_error = [i for i, line in enumerate(lines) if line.startswith("yaml.")]
        if yaml_error:
            return "not valid YAML: " + " ".join(lines[yaml_error[-1] :]).split(": ", 1)[-1]
        return lines[-1].split(": ", 1)[-1] if lines else "the files could not be merged"

    @staticmethod
    def not_live(path):
        """What a change of this file needs instead, "" when it may go live."""
        return next((needs for start, needs in NOT_LIVE if path.startswith(start)), "")
