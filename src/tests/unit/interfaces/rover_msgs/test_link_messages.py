"""The radio link messages of rover_comms: their fields stay as they are."""

import pytest
from rover_msgs.msg import LinkProbe, LinkStats

pytestmark = pytest.mark.unit


def test_probe():
    assert LinkProbe.get_fields_and_field_types() == {"seq": "uint32", "sent_ns": "int64"}


def test_stats():
    assert LinkStats.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "rtt_ms": "float",
        "rtt_p95_ms": "float",
        "loss_pct": "float",
        "phy_mbps": "float",
        "level": "uint8",
    }
    assert (LinkStats.OK, LinkStats.DEGRADED, LinkStats.POOR, LinkStats.LOST) == (0, 1, 2, 3)
