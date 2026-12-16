"""can.launch.py with actuators.launch.py, sensors.launch.py and boards.launch.py: every node
starts, the supervisor activates the drivers, the board nodes match contract.yaml and the
parameter files, and everything stops cleanly. It runs on vcan0, or without a bus where there is
none."""

import time
import unittest
from pathlib import Path

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from can_boards import CHANNEL, NO_CHANNEL, have_bus, on_every_bus
from configs_values import node_values
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import ListParameters
from rclpy.executors import SingleThreadedExecutor
from rover_test_utils import (
    contract_problems,
    isolate_domain,
    load_contract,
    unknown_parameters,
    yaml_parameters,
)

isolate_domain()

SHARE = Path(get_package_share_directory("rover_actuators"))
SENSORS = Path(get_package_share_directory("rover_sensors"))
# the wheels, the wrist and the link base have a board node only; the ODrive boards also keep a
# sensor and an actuator node
BOARD_NODE_ONLY = ("fr", "fl", "br", "bl", "wrist", "base")
# the ODrive boards of configs/can/boards.yaml and the class block each of their nodes is given
BOARDS = {"shoulder": "odrive", "elbow": "odrive"}
# node -> (board, class block, settings file)
NODES = {
    f"{board}_{side}": (board, f"{kind}_{side}", "arm.yaml")
    for board, kind in BOARDS.items()
    for side in ("sensor", "actuator")
}


def share_of(node):
    return SENSORS if node.endswith("_sensor") else SHARE


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    channel = on_every_bus(CHANNEL if have_bus() else NO_CHANNEL)
    includes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory(package)) / "launch" / file)
            ),
            launch_arguments={**arguments, "respawn": "false"}.items(),
        )
        for package, file, arguments in (
            ("rover_can_bus", "can.launch.py", {"channel": channel}),
            ("rover_actuators", "actuators.launch.py", {}),
            ("rover_sensors", "sensors.launch.py", {}),
            ("rover_can_boards", "boards.launch.py", {}),
        )
    ]
    return LaunchDescription([*includes, ReadyToTest()])


class Declared:
    """The parameters of a node in another process, in the shape unknown_parameters reads."""

    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


class TestCanSystem(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.node = rclpy.create_node("launch_probe", context=cls.context)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown(context=cls.context)

    def call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        self.assertTrue(client.wait_for_service(timeout_sec=20.0), name)
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=10.0)
        self.assertTrue(future.done(), name)
        self.node.destroy_client(client)
        return future.result()

    def test_1_the_supervisor_activates_the_driver(self):
        deadline = time.monotonic() + 20.0
        while True:
            state = self.call(GetState, "can_bus_can0/get_state", GetState.Request()).current_state
            if state.id == State.PRIMARY_STATE_ACTIVE:
                return
            self.assertLess(time.monotonic(), deadline, f"can_bus stayed {state.label}")
            time.sleep(0.1)

    def test_2_the_graph_matches_the_contract(self):
        contract = load_contract(SHARE / "contract.yaml")
        # the reading side's entries are marked by board, and all boards are in this launch
        readings = load_contract(SENSORS / "contract.yaml", by="all")
        readings = {
            side: [e for e in readings[side] if e.get("by") != "adapter"]
            for side in ("subscribes", "publishes")
        }
        # the entries of wheel_boards and the other control packages are tested with them
        theirs = {
            side: [e for e in contract[side] if not e.get("by")] + readings[side]
            for side in ("subscribes", "publishes")
        }
        self.assertEqual(contract_problems(self.node, theirs, list(NODES), 20.0), [])

    def test_3_every_parameter_of_the_files_is_declared(self):
        for node, (board, block, file) in NODES.items():
            names = self.call(
                ListParameters, f"{node}/list_parameters", ListParameters.Request()
            ).result.names
            share = share_of(node) / "config"
            params = {**yaml_parameters(share / file, block), **flat(node_values(node))}
            self.assertTrue(params, node)
            # only the actuators ship a directions file
            if (share / "directions.yaml").exists():
                directions = yaml.safe_load((share / "directions.yaml").read_text())
                if block in directions:
                    params = {**params, **yaml_parameters(share / "directions.yaml", block)}
            # a class block holds the values of every board of the class, keyed by board: the
            # node declares those of its own board
            others = {f"{b}." for b in BOARDS if b != board}
            params = {k: v for k, v in params.items() if not k.startswith(tuple(others))}
            self.assertEqual(unknown_parameters(Declared(names), params), [], node)

    def test_4_the_board_nodes_match_their_contract_and_declare_every_parameter(self):
        boards = (*BOARD_NODE_ONLY, *BOARDS)
        contract = load_contract(
            Path(get_package_share_directory("rover_can_boards")) / "contract.yaml", on=boards
        )
        nodes = [f"{board}_board" for board in boards]
        self.assertEqual(contract_problems(self.node, contract, nodes, 20.0), [])
        for node in nodes:
            names = self.call(
                ListParameters, f"{node}/list_parameters", ListParameters.Request()
            ).result.names
            params = node_values(node)
            self.assertTrue(params, node)
            self.assertEqual(unknown_parameters(Declared(names), params), [], node)


def flat(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(flat(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
