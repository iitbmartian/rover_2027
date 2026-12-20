"""The real bench node of rover_bench as a process of a test.

Example:
    with BenchProcess.running(tmp_path) as node:
        ...
"""

from contextlib import contextmanager
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from configs_values import CONFIGS
from rover_configs.bench_parameters import BenchParameters
from rover_configs.loader import ConfigLoader
from rover_test_utils import NodeProcess


class BenchProcess:
    """Holds no state."""

    @staticmethod
    def argv(folder):
        """bench_node with its parameters from rover_configs, written into `folder`."""
        values = BenchParameters(ConfigLoader(CONFIGS).load(), CONFIGS).nodes()["bench"]
        path = Path(folder) / "bench.yaml"
        path.write_text(yaml.safe_dump({"bench": {"ros__parameters": values}}))
        executable = Path(get_package_prefix("rover_bench")) / "lib" / "rover_bench" / "bench_node"
        return [str(executable), "--ros-args", "-r", "__node:=bench", "--params-file", str(path)]

    @classmethod
    @contextmanager
    def running(cls, folder):
        """The NodeProcess of the Bench, ended by SIGINT. A killed node stays on the ROS graph for
        some seconds, and the next test would send its goal to that one."""
        with NodeProcess(cls.argv(folder)) as node:
            try:
                yield node
            finally:
                if node.alive():
                    node.stop()
