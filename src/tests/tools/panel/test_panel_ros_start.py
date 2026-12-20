"""RoverHub starts the ROS half of `rover up` with the arguments it takes."""

import os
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

    def create_subscription(self, kind, topic, callback, qos, raw=False):
        self.heard.append((kind, topic, callback, raw))


def test_every_callback_of_the_panel_takes_the_message_it_subscribes_to():
    """A field that a message no longer has would end the ROS thread at the first message."""
    pytest.importorskip("rclpy")
    pytest.importorskip("rover_msgs")
    import yaml
    from rclpy.serialization import serialize_message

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
    for kind, topic, callback, raw in node.heard:
        try:
            message = kind()
            if topic.startswith("hw/"):
                message.board = topic.split("/")[1]  # an empty name would be left out
            callback(serialize_message(message) if raw else message)
        except AttributeError as error:
            pytest.fail(f"{topic}: {error}")


def joint_health(*reasons):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.serialization import serialize_message

    top = DiagnosticStatus(name="joint_states", level=b"\x02", message="not published")
    values = [
        KeyValue(key="reasons", value=",".join(reasons)),
        KeyValue(key="angle", value="nan"),
        KeyValue(key="age", value="0.1"),
    ]
    joint = DiagnosticStatus(name="fl_steer", level=b"\x02", values=values)
    return serialize_message(DiagnosticArray(status=[top, joint]))


def test_the_joint_health_is_read_at_most_five_times_a_second():
    pytest.importorskip("rclpy")
    pytest.importorskip("rover_msgs")
    from panel.data.hardware_data import HardwareBook
    from panel.data.hardware_link import HardwareLink

    book = HardwareBook(lambda: 0.0)
    link = object.__new__(HardwareLink)
    link._book, link._joints_at = book, float("-inf")
    link._on_joints(joint_health("magnet_missing", "not_calibrated"))
    link._on_joints(joint_health("stale"))  # the same moment: not read
    view = book.view()
    (row,) = view.joints.rows
    assert (row.reason, row.angle, row.age) == ("magnet missing, not calibrated", None, 0.1)
    assert view.joints.level == "error"
    assert [r.level for r in view.health.rows if r.name == "mobility"] == ["error"]


def test_the_network_file_is_for_this_program_and_gives_way_to_the_persons_own(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "tools" / "pi"))
    from up.quick_network import VARIABLE, quick_network

    monkeypatch.delenv(VARIABLE, raising=False)
    with quick_network(REPO):
        text = Path(os.environ[VARIABLE]).read_text(encoding="utf-8")
        assert "<non_blocking_send>true</non_blocking_send>" in text
    assert VARIABLE not in os.environ  # the programs it starts wait for their sends as before
    monkeypatch.setenv(VARIABLE, "mine.xml")
    with quick_network(REPO):
        assert os.environ[VARIABLE] == "mine.xml"
    assert os.environ[VARIABLE] == "mine.xml"
