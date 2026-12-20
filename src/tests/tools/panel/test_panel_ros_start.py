"""RoverHub starts the ROS half of `rover up` with the arguments it takes."""

from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest

from panel.data.events import EventLog

pytestmark = pytest.mark.unit
REPO = Path(__file__).resolve().parents[4]


@pytest.mark.parametrize("simulator", ["", "gazebo"])
def test_the_hub_starts_ros_with_the_settings_of_its_target(simulator, monkeypatch):
    pytest.importorskip("rclpy")
    for folder in ("commands", "pi"):
        monkeypatch.syspath_prepend(str(REPO / "tools" / folder))
    try:
        import rover_up
        from up import ros_side  # noqa: F401, patched below

        from panel.data.rover_hub import RoverHub
    except ImportError as error:  # not built here
        pytest.skip(str(error))
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")  # put back afterwards
    hub = object.__new__(RoverHub)
    hub._repo, hub._simulator = REPO, simulator
    hub._built = SimpleNamespace(session=None)
    hub._readings = hub._topics = hub._buses = hub._arm = None
    hub.events = EventLog()
    hub._link_hardware = lambda: None
    settings = SimpleNamespace(up=SimpleNamespace(server={"domain": 77}))
    with (
        mock.patch("up.ros_side.RosSide", autospec=True) as ros,
        mock.patch("panel.data.ros_link.RosLink"),
    ):
        hub._start_ros(settings)  # autospec: a wrong argument is a TypeError
    target = rover_up.SIMULATORS[simulator] if simulator else rover_up.REAL_SETTINGS
    assert REPO / target in ros.call_args.args and (REPO / target).is_file()


class RecordingNode:
    """Keeps every subscription instead of making it."""

    def __init__(self):
        self.heard = []

    def create_subscription(self, kind, topic, callback, qos):
        self.heard.append((kind, topic, callback))


def test_every_callback_of_the_panel_takes_the_message_it_subscribes_to():
    """A field that a message no longer has would end the ROS thread at the first message."""
    pytest.importorskip("rclpy")
    pytest.importorskip("rover_msgs")
    import yaml

    from panel.data.arm_readings import ArmReadings
    from panel.data.hardware_data import HardwareBook
    from panel.data.hardware_link import HardwareLink
    from panel.data.readings import Readings
    from panel.data.ros_link import RosLink

    text = (REPO / "tools/rover_dashboard/config/dashboard.yaml").read_text(encoding="utf-8")
    board, node = yaml.safe_load(text), RecordingNode()
    topics, buses = board["topics"], ("can0", "can1")
    arm = ArmReadings(lambda: 0.0, ArmReadings.motor_names(REPO))
    RosLink(node, Readings(lambda: 0.0), topics, buses, arm)
    computers = {"pi": topics["computer_pi"]}
    heartbeat = board["board_heartbeat"]
    HardwareLink(
        node, HardwareBook(lambda: 0.0), topics, buses, board["boards"], heartbeat, computers
    )
    assert len(node.heard) > 15
    for kind, topic, callback in node.heard:
        try:
            message = kind()
            if topic.startswith("hw/"):
                message.board = topic.split("/")[1]  # an empty name would be left out
            callback(message)
        except AttributeError as error:
            pytest.fail(f"{topic}: {error}")
