"""can_manager.yaml repeats what other files hold, because each node reads its own: compared here."""

import subprocess
import sys
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.unit

HARDWARE = Path(__file__).resolve().parents[3] / "hardware"
SIZES = {"uint8": 1, "int8": 1, "uint16": 2, "int16": 2, "uint32": 4, "int32": 4, "float32": 4}


def params(package, name, node):
    path = HARDWARE / package / "config" / name
    return yaml.safe_load(path.read_text())[node]["ros__parameters"]


MANAGER = params("rover_can", "can_manager.yaml", "can_manager")
BUS = params("rover_can", "can_bus.yaml", "can_bus")
WHEEL = params("rover_actuation", "wheels.yaml", "wheel")
WRIST = params("rover_actuation", "arm.yaml", "wrist")
BASE = params("rover_actuation", "arm.yaml", "base")
ODRIVE = params("rover_actuation", "arm.yaml", "odrive")


def messages(bus_class, side):
    spec = MANAGER["class"][bus_class]
    return {name: spec["message"][name] for name in spec[side]}


def wire(message):
    return message["type"], message["length"]


def fields_end(message):
    """The bytes a decoder reads of a message of arm.yaml."""
    fields = [v for v in message.values() if isinstance(v, dict) and "offset" in v]
    return max(f["offset"] + SIZES[f["type"]] for f in fields)


def test_the_boards_are_those_of_the_driver():
    assert MANAGER["devices"] == BUS["devices"]
    assert MANAGER["classes"] == BUS["classes"]
    for name in BUS["devices"]:
        mine, theirs = MANAGER["device"][name], BUS["device"][name]
        assert (mine["node_id"], mine["class"]) == (theirs["node_id"], theirs["class"]), name
    assert (MANAGER["id_shift"], MANAGER["bitrate"]) == (BUS["id_shift"], BUS["bitrate"])


def test_the_node_ids_are_those_of_the_decoders():
    ids = {name: board["node_id"] for name, board in MANAGER["device"].items()}
    assert {w: ids[w] for w in WHEEL["node_id"]} == WHEEL["node_id"]
    assert (ids["wrist"], ids["base"]) == (WRIST["node_id"], BASE["node_id"])
    assert [ids[d] for d in ODRIVE["devices"]] == ODRIVE["node_ids"]


@pytest.mark.parametrize("bus_class", BUS["classes"])
def test_what_is_sent_is_what_the_driver_sends(bus_class):
    spec = BUS["class"][bus_class]
    assert {n: wire(m) for n, m in messages(bus_class, "tx").items()} == {
        n: wire(spec[n]) for n in spec["tx"]
    }


def test_what_the_wheels_send_is_what_their_decoder_reads():
    names = ("motor", "sensor", "limit", "heartbeat_reply")
    assert {n: wire(m) for n, m in messages("wheel", "rx").items()} == {
        n: wire(WHEEL[n]) for n in names
    }


@pytest.mark.parametrize(
    "bus_class, name, decoder",
    [("wrist", "feedback", WRIST), ("base", "feedback", BASE), ("odrive", "heartbeat", ODRIVE)],
)
def test_what_the_arm_boards_send_is_what_their_decoder_reads(bus_class, name, decoder):
    assert list(messages(bus_class, "rx")) == [name]
    assert wire(messages(bus_class, "rx")[name]) == (
        decoder[name]["type"],
        fields_end(decoder[name]),
    )


def test_the_heartbeats_are_those_of_the_decoders():
    classes = MANAGER["class"]
    wheel = classes["wheel"]
    assert (wheel["heartbeat"], wheel["heartbeat_request"]) == ("heartbeat_reply", "heartbeat")
    assert wheel["message"]["heartbeat_reply"]["type"] == WHEEL["heartbeat_reply"]["type"]
    assert wheel["message"]["heartbeat"]["type"] == WHEEL["heartbeat"]["type"]
    odrive = classes["odrive"]
    assert odrive["message"][odrive["heartbeat"]]["type"] == ODRIVE["heartbeat"]["type"]
    assert "heartbeat_request" not in odrive  # an ODrive sends it unasked
    for name in ("wrist", "base"):
        assert "heartbeat" not in classes[name]
    assert MANAGER["heartbeat_timeout"] == WHEEL["heartbeat"]["timeout"]
    assert MANAGER["heartbeat_timeout"] == ODRIVE["heartbeat_timeout"]


def test_rover_can_runs_the_client():
    rover = HARDWARE.parents[1] / "rover"
    out = subprocess.run(
        [sys.executable, rover, "--dry-run", "can", "stop", "fr", "fl"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "ros2 run rover_can can_control stop fr fl" in out.stdout
