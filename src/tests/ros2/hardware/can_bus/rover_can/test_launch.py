"""can.launch.py of one bus, without manager and supervisor: the driver starts and activates itself,
matches contract.yaml and driver.yaml, and stops cleanly. It runs on vcan0, or without a bus where
there is none. The supervisor and the manager have their own tests."""

import os
import time
import unittest
from pathlib import Path

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from can_boards import CHANNEL, NO_CHANNEL, have_bus
from configs_values import CONFIG, DRIVER_FILE, every_bus, node_values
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

SHARE = Path(get_package_share_directory("rover_can"))


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / "launch" / "can.launch.py")),
        launch_arguments={
            "buses": CONFIG.buses[0].name,
            "channel": CHANNEL if have_bus() else NO_CHANNEL,
            "composed": "false",
            "respawn": "false",
            "manager": "false",
            "supervisor": "false",
            "can_params": str(DRIVER_FILE),
        }.items(),
    )
    return LaunchDescription([include, ReadyToTest()])


def flat(values, prefix=""):
    """Nested parameters as {dotted name: value}."""
    out = {}
    for key, value in values.items():
        if isinstance(value, dict):
            out.update(flat(value, f"{prefix}{key}."))
        else:
            out[prefix + key] = value
    return out


class Declared:
    """The parameters of a node in another process, in the shape unknown_parameters reads."""

    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


class TestCanBus(unittest.TestCase):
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

    def test_1_it_activates_by_itself(self):
        deadline = time.monotonic() + 20.0
        while True:
            state = self.call(GetState, "can_bus_can0/get_state", GetState.Request()).current_state
            if state.id == State.PRIMARY_STATE_ACTIVE:
                return
            self.assertLess(time.monotonic(), deadline, f"can_bus stayed {state.label}")
            time.sleep(0.1)

    def test_2_the_graph_matches_the_contract(self):
        contract = load_contract(SHARE / "contract.yaml")
        # the launch starts the driver of one bus: the other buses' board topics are not its own
        boards = node_values("can_bus_can0")["devices"]
        other = {
            f"can/{b}/{way}"
            for b in every_bus("can_bus")["devices"]
            if b not in boards
            for way in ("rx", "tx")
        }
        for side in ("subscribes", "publishes"):
            contract[side] = [e for e in contract[side] if e["topic"] not in other]
        problems = contract_problems(self.node, contract, ["can_bus_can0"])
        # every lifecycle node publishes this one, it is not part of the contract
        self.assertEqual([p for p in problems if "transition_event" not in p], [])

    def test_3_every_parameter_of_the_file_is_declared(self):
        names = self.call(
            ListParameters, "can_bus_can0/list_parameters", ListParameters.Request()
        ).result.names
        settings = yaml_parameters(os.fspath(DRIVER_FILE), "can_bus")
        params = {**settings, **flat(node_values("can_bus_can0"))}
        self.assertTrue(params)
        self.assertEqual(unknown_parameters(Declared(names), params), [])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
