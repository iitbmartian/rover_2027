"""arm_ik warns while the operator jogs in ik mode, and publishes nothing."""

import pytest
from rover_msgs.msg import ArmJog
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from std_msgs.msg import String
from test_arm_mode import build

pytestmark = pytest.mark.ros


def test_a_jog_in_ik_mode_is_warned_about_at_most_every_5_s(ros, monkeypatch):
    node = build("arm_ik")
    warnings = []
    monkeypatch.setattr(node, "warn", lambda text: warnings.append(text))
    probe = Probe("arm_operator")
    mode = probe.create_publisher(String, "arm/mode", LATCHED)
    jog = probe.create_publisher(ArmJog, "arm/jog", 10)
    with ros.running(probe, node):
        jog.publish(ArmJog(base=1.0))
        mode.publish(String(data="ik"))
        wait_for(lambda: node.mode == "ik", 10, "the mode")
        for _ in range(3):
            jog.publish(ArmJog(base=1.0))
        wait_for(lambda: warnings, 10, "the warning")
        jog.publish(ArmJog())
        published = node.get_publisher_names_and_types_by_node("arm_ik", "/")
    assert warnings == ["arm mode ik: IK is not mapped yet, the arm holds still"]
    assert sorted(name for name, _ in published) == ["/parameter_events", "/rosout"]
