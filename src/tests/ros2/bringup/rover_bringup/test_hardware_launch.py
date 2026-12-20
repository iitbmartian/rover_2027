"""hardware.launch.py: boards:=fr starts the bus of fr, its board node, its command mux, the Bench,
wheel_joints and the model (one robot_state_publisher) only, an unknown board stops the launch with
the known ones, and the overrides reach the board nodes. The bus is vcan0, or an interface that
does not exist where there is none (the driver then stays unconfigured)."""

import pytest
import yaml
from board_node_files import parameter_file
from can_boards import CHANNEL, NO_CHANNEL, have_bus
from configs_values import CONFIG
from rcl_interfaces.srv import GetParameters
from rover_test_utils import NodeProcess, Probe, wait_for

pytestmark = pytest.mark.rostest

LAUNCH = ["ros2", "launch", "rover_bringup", "hardware.launch.py"]


def running(probe):
    return {name for name, _ in probe.get_node_names_and_namespaces()}


def channel_of(board):
    return f"{CONFIG.node(board).bus}={CHANNEL if have_bus() else NO_CHANNEL}"


@pytest.mark.limit(120)
def test_one_board_starts_its_bus_and_no_other_and_the_overrides_reach_its_node(ros, tmp_path):
    bus = CONFIG.node("fr").bus
    others = [b for b in CONFIG.buses if b.name != bus and CONFIG.nodes_on(b.name)]
    assert others, "configs/can has one bus only: the check proves nothing"
    overrides = tmp_path / "overrides.yaml"
    overrides.write_text(yaml.safe_dump({"fr_board": {"ros__parameters": {"health_period": 0.25}}}))
    launch = NodeProcess(
        [
            *LAUNCH,
            "boards:=fr",
            f"channel:={channel_of('fr')}",
            f"params:={parameter_file('fr', tmp_path)}",
            f"overrides:={overrides}",
            "supervisor:=false",
            "respawn:=false",
        ]
    )
    probe = Probe("hardware_launch_probe")
    try:
        with ros.running(probe):
            started = {
                "fr_board",
                "fr_command_mux",
                "bench",
                "wheel_joints",
                "robot_state_publisher",
            }
            wait_for(lambda: started <= running(probe), 40, "the board node and what runs on it")
            wait_for(
                lambda: CONFIG.bus(bus).manager in running(probe), 40, "the manager of the bus"
            )
            nodes = running(probe)
            names = [name for name, _ in probe.get_node_names_and_namespaces()]
            assert names.count("robot_state_publisher") == 1
            for other in others:
                assert other.driver not in nodes and other.manager not in nodes, other.name
            assert not nodes & {"fl_board", "wrist_board", "shoulder_board", "fl_command_mux"}
            request = GetParameters.Request(names=["health_period"])
            answer = probe.call(GetParameters, "/fr_board/get_parameters", request, 10.0)
            assert answer.values[0].double_value == 0.25
    finally:
        launch.stop()


@pytest.mark.limit(60)
def test_an_unknown_board_stops_the_launch_with_the_known_ones():
    launch = NodeProcess([*LAUNCH, "boards:=nobody"])
    try:
        assert launch.wait_exit(30.0) not in (None, 0), launch.output()
        assert "not a board: nobody" in launch.output()
        assert "fr" in launch.output()
    finally:
        launch.stop()
