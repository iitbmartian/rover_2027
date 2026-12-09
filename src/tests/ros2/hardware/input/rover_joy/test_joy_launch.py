"""joy.launch.py starts the driver, which publishes joy as the contract says, with no device."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import ListParameters
from rover_test_utils import (
    NodeProcess,
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.rostest

SHARE = Path(get_package_share_directory("rover_joy"))


class Declared:
    """The parameter names of a running node, in the shape unknown_parameters reads."""

    def __init__(self, probe, node):
        client = probe.create_client(ListParameters, f"/{node}/list_parameters")
        wait_for(client.service_is_ready, 20, f"{node} parameters")
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10, "the parameter list")
        self._names = future.result().result.names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self._names)


def test_the_launch_starts_joy_node_with_the_listed_names_and_settings(ros):
    launch = NodeProcess(["ros2", "launch", "rover_joy", "joy.launch.py"])
    probe = Probe("joy_probe")
    try:
        with ros.running(probe):
            contract = load_contract(SHARE / "contract.yaml")
            assert contract_problems(probe, contract, ["joy_node"], timeout=30) == []
            params = yaml_parameters(SHARE / "config" / "joy.yaml", "joy_node")
            assert unknown_parameters(Declared(probe, "joy_node"), params) == []
    finally:
        launch.stop()


def test_the_launch_declares_the_arguments_that_an_including_launch_file_passes():
    launch = NodeProcess(["ros2", "launch", "rover_joy", "joy.launch.py", "--show-args"])
    code = launch.wait_exit()
    text = launch.output()
    assert code == 0, text
    for name in ("params", "late_params", "names", "use_sim_time"):
        assert f"'{name}'" in text
