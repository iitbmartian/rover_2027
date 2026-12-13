"""Read parameters from running nodes, and check them against the settings of the run."""

import time
from pathlib import Path

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

from localisation_testing import forwarding

TIMEOUT = 30.0  # s of wall time for the answers of all nodes


def plain(value):
    """A parameter value as plain Python, arrays as lists."""
    if value is None or isinstance(value, bool | int | float | str):
        return value
    return [plain(v) for v in value]


def read(node, wanted):
    """{node name: {parameter: value}} of the nodes and parameters of `wanted`."""
    found = {}
    deadline = time.monotonic() + TIMEOUT
    for target, parameters in wanted.items():
        client = node.create_client(GetParameters, f"/{target}/get_parameters")
        if not client.wait_for_service(timeout_sec=max(0.1, deadline - time.monotonic())):
            raise RuntimeError(f"no running node {target} to read the parameters of")
        names = sorted(parameters)
        future = client.call_async(GetParameters.Request(names=names))
        while not future.done():
            if time.monotonic() > deadline:
                raise RuntimeError(f"{target} did not answer with its parameters")
            rclpy.spin_once(node, timeout_sec=0.01)
        values = future.result().values
        # a node that has none of a list of names answers with an empty list
        found[target] = {
            name: plain(parameter_value_to_python(value)) if value.type else None
            for name, value in zip(names, values, strict=False)
        }
        node.destroy_client(client)
    return found


def check(
    node, base_file, algorithms, use, record, sim_time=True, wheel_inputs=("individual_wheels",)
):
    """Write what the nodes run with to `record`, raise if it is not what was chosen. Returns the
    number of parameters compared."""
    wanted = forwarding.expected(base_file, algorithms, use, sim_time, wheel_inputs)
    found = read(node, wanted)
    Path(record).write_text(yaml.safe_dump(found, sort_keys=True))
    wrong = forwarding.mismatches(wanted, found)
    if wrong:
        raise RuntimeError(f"{len(wrong)} parameters are not as chosen:\n" + "\n".join(wrong[:20]))
    return forwarding.count(wanted)
