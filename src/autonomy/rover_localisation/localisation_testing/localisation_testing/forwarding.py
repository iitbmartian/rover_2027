"""Whether the running nodes have the parameters that the settings of a run say. No ROS here.

The expected values come from the same functions the launch files use, applied to the base file of
the run. What is read from the running nodes is compared with them.
"""

import importlib
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rover_localization_base import base_settings, rl_settings, wheel_settings

from localisation_testing.filters import ALGORITHMS, chain_input, instances

# the filters of robot_localization: their node and section. The others are written here
LIBRARY = {"ekf": ("ekf_filter_node", "ekf"), "ukf": ("ukf_filter_node", "ukf")}
OWN_NODES = {
    "ukf_custom": "ukf_custom_node",
    "aekf": "aekf_node",
    "aekf_paper": "aekf_paper_node",
    "histogram": "histogram_filter_node",
}


def expected(base_file, algorithms, use, sim_time=True, wheel_inputs=("individual_wheels",)):
    """{node: {parameter: value}} of a run with the sensor setup `use` (imu, gps, noisy).

    A filter runs once for each of the wheel inputs, its node named as in Instance.suffix.
    """
    base = base_settings.load_base(base_file)
    clock = str(sim_time)
    given = {
        "use_imu": str(use.imu),
        "use_gps": str(use.gps),
        "use_sim_time": clock,
        "noisy_wheels": str(use.noisy),
    }
    on = wheel_settings.wheel_switches(
        base,
        {
            "noisy_wheels": str(use.noisy),
            "use_sim_time": clock,
            "wheel_input": chain_input(wheel_inputs),
        },
    )
    out = wheel_settings.node_parameters(base, on)
    if use.gps:
        out["gps_relay"] = wheel_settings.gps_relay_parameters(base)
        switches = rl_settings.switches(
            base, rl_settings.FILTER_SWITCHES, given | {"wheel_input": wheel_inputs[0]}
        )
        navsat = {"navsat": base["navsat"] | {"imu_topic": base["sensors"]["imu"]["topic"]}}
        out["navsat_transform_node"] = rl_settings.navsat_parameters(navsat, switches)[0]
    given |= {"publish_tf": "false", "wheel_chain": "false"}
    for instance in instances(algorithms, wheel_inputs):
        name = instance.algorithm
        package = ALGORITHMS[name].package
        path = Path(get_package_share_directory(package)) / "config" / "localization.yaml"
        if name in LIBRARY:
            node, section = LIBRARY[name]
            settings = base_settings.load_library_filter(path, section, base_file)
        else:
            node = OWN_NODES[name]
            module = importlib.import_module(f"{package}.settings")
            settings = module.load(path, base_file)
        given_here = given | {"wheel_input": instance.wheel_input}
        switches = rl_settings.switches(settings, rl_settings.FILTER_SWITCHES, given_here)
        if name in LIBRARY:
            out[node + instance.suffix] = rl_settings.filter_parameters(settings, switches, section)
        else:
            out[node + instance.suffix] = module.node_parameters(settings, switches)
    return out


def same(wanted, found):
    if isinstance(wanted, bool) or isinstance(found, bool):
        return wanted is found
    if isinstance(wanted, int | float) and isinstance(found, int | float):
        return math.isclose(wanted, found, rel_tol=1e-9, abs_tol=1e-12)
    if isinstance(wanted, list | tuple):
        if not isinstance(found, list | tuple) or len(wanted) != len(found):
            return False
        return all(map(same, wanted, found))
    return wanted == found


def mismatches(wanted, found):
    """Lines saying where {node: {parameter: value}} read from the nodes differs from wanted."""
    out = []
    for node, parameters in wanted.items():
        for name, value in parameters.items():
            actual = found.get(node, {}).get(name)
            if not same(value, actual):
                out.append(f"{node} {name}: chosen {value!r}, running {actual!r}")
    return out


def count(wanted):
    return sum(len(parameters) for parameters in wanted.values())
