"""Every name in config/link.yaml exists, with the right direction, in the package that owns it.

A topic renamed in one package would otherwise stop crossing the radio without any error.
"""

from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).resolve().parents[5]
LINK = yaml.safe_load((SRC / "hardware/comms/rover_comms/config/link.yaml").read_text())

pytestmark = pytest.mark.unit


def contracts(side):
    """{'/name': set of packages} of one side of every contract.yaml under src."""
    found = {}
    for path in SRC.glob("*/**/contract.yaml"):
        data = yaml.safe_load(path.read_text()) or {}
        for entry in data.get(side) or []:
            name = "/" + str(entry.get("topic") or entry.get("name")).lstrip("/")
            found.setdefault(name, set()).add(path.parent.name)
    return found


BASE = {"rover_teleop", "rover_camera_viewer"}  # the packages that run at the base station


@pytest.mark.parametrize("topic", LINK["topics"], ids=lambda t: t["name"])
def test_a_listed_topic_is_published_on_the_side_it_says(topic):
    publishers = contracts("publishes").get(topic["name"], set())
    if topic["from"] == "base":
        assert publishers & (BASE | {"rover_comms"}), publishers
    else:
        assert publishers - BASE, publishers


@pytest.mark.parametrize("kind", ["services", "actions"])
def test_listed_services_and_actions_are_served_on_the_rover(kind):
    served = contracts(kind)
    for entry in LINK[kind]:
        assert entry["server"] == "rover"
        assert served.get(entry["name"], set()) - BASE, entry["name"]


def test_what_the_base_needs_to_drive_and_stop_crosses():
    topics = {(t["name"], t["from"]) for t in LINK["topics"]}
    assert {("/cmd_vel_teleop", "base"), ("/safety/estop", "rover")} <= topics
    assert "/safety/estop_request" in {s["name"] for s in LINK["services"]}
