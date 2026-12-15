"""The example line in docs/hardware/power_box_packet.md is a packet that the decoder accepts."""

import re
from pathlib import Path

import pytest
from packet_support import settings
from rover_health.power_box.packet import PacketDecoder

pytestmark = pytest.mark.unit

DOC = Path(__file__).resolve().parents[5] / "docs" / "hardware" / "power_box_packet.md"


def test_the_example_of_the_document_decodes():
    line = re.search(r"^(PB1,\S+\*[0-9A-F]{2})$", DOC.read_text(encoding="utf-8"), re.MULTILINE)
    assert line, "the document has no example line"
    packet = PacketDecoder(settings()).decode(line.group(1).encode("ascii"))
    assert packet["battery_volts"] == 24.6
    assert packet["soc"] == pytest.approx(0.875)
