"""Every setting of rover_sensors config/directions.yaml is flipped here and the readings have to
turn with it. The file as it is changes nothing."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rover_msgs.msg import CanFrame
from rover_test_utils import NodeProcess, Probe, settle, wait_for, yaml_parameters
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_sensors"))
DIRECTIONS = SHARE / "config" / "directions.yaml"
LIMIT = 10
SWAP, ONE = "swap_limit_switches", "limit_pressed_is_one"


def leaves(node):
    return yaml_parameters(DIRECTIONS, node)


def switches(ros, node, files, boards, params):
    """ls_<board> for a limit frame [200, 0] (left reads set) of each board."""
    program = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    argv = [str(program / f"{node}_node"), "--ros-args"]
    for path in files:
        argv += ["--params-file", str(path)]
    for name, value in params.items():
        argv += ["-p", f"{name}:={str(value).lower()}"]
    probe = Probe(f"{node}_directions")
    rx = {b: probe.create_publisher(CanFrame, f"can/{b}/rx", 100) for b in boards}
    for board in boards:
        probe.listen(f"ls_{board}", Int8MultiArray, 100)
    with ros.running(probe), NodeProcess(argv):
        for board in boards:
            wait_for(rx[board].get_subscription_count, 10.0, "the sensor node")
            wait_for(lambda b=board: probe.count_publishers(f"ls_{b}"), 10.0, "ls")
        settle(0.3)
        for board in boards:
            rx[board].publish(CanFrame(type=LIMIT, length=2, data=[200, 0, 0, 0, 0, 0, 0, 0]))
        for board in boards:
            probe.wait_for_messages(f"ls_{board}")
        return {board: probe.data(f"ls_{board}")[0] for board in boards}


# what [left set, right clear] reads as with the two settings
READ = {(False, True): [1, 0], (True, True): [0, 1], (False, False): [0, 1], (True, False): [1, 0]}


@pytest.mark.limit(40)
@pytest.mark.parametrize("swap,one", READ)
def test_the_limit_switches_of_the_link_base(ros, swap, one):
    files = [full(SHARE / "config" / "arm.yaml"), DIRECTIONS]
    got = switches(ros, "base_sensor", files, ("base",), {SWAP: swap, ONE: one})
    assert got == {"base": READ[swap, one]}


@pytest.mark.limit(40)
def test_the_file_as_it_is_changes_no_switch(ros):
    files = [full(SHARE / "config" / "arm.yaml"), DIRECTIONS]
    assert switches(ros, "base_sensor", files, ("base",), {}) == {"base": [1, 0]}


def test_every_setting_of_the_file_is_flipped_here():
    blocks = yaml.safe_load(DIRECTIONS.read_text())
    found = {(block, name) for block in blocks for name in leaves(block)}
    assert found == {("base_sensor", key) for key in (SWAP, ONE)}
