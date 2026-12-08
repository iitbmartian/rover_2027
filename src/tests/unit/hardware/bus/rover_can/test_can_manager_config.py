"""What can_manager reads agrees with the driver and the board nodes. All take their boards and
frames from configs/, so these checks guard the builder and the settings that stay in each file."""

import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from board_files import board_files
from configs_values import DRIVER_FILE, MANAGER_FILE, every_bus, merged

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[6]
FOLDERS = {
    "rover_can": "bus/rover_can",
    "rover_actuators": "drive/rover_actuators",
    "rover_sensors": "drive/rover_sensors",
}
SIZES = {"uint8": 1, "int8": 1, "uint16": 2, "int16": 2, "uint32": 4, "int32": 4, "float32": 4}


def folder(package):
    return REPO / "src" / "hardware" / FOLDERS[package]


def params(package, name, node):
    path = folder(package) / "config" / name
    return yaml.safe_load(path.read_text())[node]["ros__parameters"]


def board(name, node):
    return board_files(folder, name)[node]["ros__parameters"]


MANAGER = merged(
    yaml.safe_load(MANAGER_FILE.read_text())["can_manager"]["ros__parameters"],
    every_bus("can_manager"),
)
BUS = merged(
    yaml.safe_load(DRIVER_FILE.read_text())["can_bus"]["ros__parameters"], every_bus("can_bus")
)
WHEEL = board("wheels.yaml", "wheel")
ARM = {n: board("arm.yaml", n) for n in ("wrist", "base", "gripper")}
ODRIVE = board("arm.yaml", "odrive")
DECODERS = {"wheel_legacy": WHEEL, "odrive": ODRIVE, **ARM}

# class -> side -> the manager's name of a message: its name in the decoder's file
WHEEL_NAMES = {
    "rx": {
        "motor": "motor",
        "sensor": "sensor",
        "sensor_check_reply": "sensor_check",
        "limit": "limit",
        "heartbeat_reply": "heartbeat_reply",
    },
    "tx": {
        "drive_pwm": "drive_pwm",
        "steer_pwm": "steer_pwm",
        "heartbeat": "heartbeat",
        "sensor_check": "sensor_check_request",
    },
}
ARM_NAMES = {
    "wrist": {
        "rx": {"feedback": "feedback", "heartbeat_reply": "heartbeat_reply"},
        "tx": {"motors": "command", "heartbeat": "heartbeat"},
    },
    "base": {
        "rx": {"feedback": "feedback", "limit": "limit", "heartbeat_reply": "heartbeat_reply"},
        "tx": {"motors": "command", "heartbeat": "heartbeat"},
    },
    "gripper": {
        "rx": {"feedback": "feedback", "heartbeat_reply": "heartbeat_reply"},
        "tx": {
            "motors": "command",
            "heartbeat": "heartbeat",
            "start": "start",
            "sensor_check": "sensor_check",
        },
    },
}
NAMES = {"wheel_legacy": WHEEL_NAMES, **ARM_NAMES}


def messages(board_class, side):
    spec = MANAGER["class"][board_class]
    return {name: spec["message"][name] for name in spec[side]}


def wire(message):
    return message["type"], message["length"]


def decoder_messages(decoder):
    """The messages a decoder's file describes: the entries with a type."""
    return {k for k, v in decoder.items() if isinstance(v, dict) and "type" in v}


def test_the_boards_are_those_of_the_driver():
    assert MANAGER["devices"] == BUS["devices"]
    assert MANAGER["classes"] == BUS["classes"]
    assert set(MANAGER["classes"]) == set(DECODERS)
    for name in BUS["devices"]:
        mine, theirs = MANAGER["device"][name], BUS["device"][name]
        assert (mine["node_id"], mine["class"]) == (theirs["node_id"], theirs["class"]), name
    assert (MANAGER["id_shift"], MANAGER["bitrate"]) == (BUS["id_shift"], BUS["bitrate"])


def test_the_node_ids_are_those_of_the_decoders():
    ids = {name: board["node_id"] for name, board in MANAGER["device"].items()}
    assert {w: ids[w] for w in WHEEL["node_id"]} == WHEEL["node_id"]
    for name, decoder in ARM.items():
        assert ids[decoder["device"]] == decoder["node_id"], name
    assert [ids[d] for d in ODRIVE["devices"]] == ODRIVE["node_ids"]
    covered = [*WHEEL["node_id"], *(d["device"] for d in ARM.values()), *ODRIVE["devices"]]
    assert sorted(covered) == sorted(MANAGER["devices"])


@pytest.mark.parametrize("board_class", BUS["classes"])
def test_what_is_sent_is_what_the_driver_sends(board_class):
    spec = BUS["class"][board_class]
    assert {n: wire(m) for n, m in messages(board_class, "tx").items()} == {
        n: wire(spec[n]) for n in spec["tx"]
    }


@pytest.mark.parametrize("board_class", NAMES)
def test_the_messages_are_those_of_the_decoder(board_class):
    decoder, names = DECODERS[board_class], NAMES[board_class]
    # the heartbeat reply is judged by the manager alone once a board's nodes no longer read it
    if "heartbeat_reply" not in decoder:
        names = {
            s: {k: v for k, v in n.items() if k != "heartbeat_reply"} for s, n in names.items()
        }
    for side in ("rx", "tx"):
        known = messages(board_class, side)
        assert {n: wire(known[n]) for n in known if n in names[side]} == {
            mine: wire(decoder[theirs]) for mine, theirs in names[side].items()
        }, side
        assert set(known) - set(names[side]) <= {"heartbeat_reply"}, side
    # every message of the decoder's file is known to the manager
    assert decoder_messages(decoder) == {*names["rx"].values(), *names["tx"].values()}


def test_the_odrive_heartbeat_is_the_one_its_decoder_reads():
    assert list(messages("odrive", "rx")) == ["heartbeat"]
    heartbeat = ODRIVE["heartbeat"]
    fields = [v for v in heartbeat.values() if isinstance(v, dict)]
    end = max(f["offset"] + SIZES[f["type"]] for f in fields)
    assert wire(messages("odrive", "rx")["heartbeat"]) == (heartbeat["type"], end)
    for name, spec in BUS["class"]["odrive"].items():
        if name in ODRIVE:  # the commands the decoder writes
            assert wire(spec) == wire(ODRIVE[name]), name


def test_the_heartbeats_are_those_of_the_decoders():
    classes = MANAGER["class"]
    for name in NAMES:
        spec = classes[name]
        assert (spec["heartbeat"], spec["heartbeat_request"]) == ("heartbeat_reply", "heartbeat")
        beat = DECODERS[name]["heartbeat"]
        assert (
            beat.get("timeout", MANAGER["heartbeat_timeout"]) == MANAGER["heartbeat_timeout"]
        ), name
        assert beat["period"] < MANAGER["heartbeat_timeout"], name
        # the reply is as wide as the sum the decoder reads
        if "heartbeat_reply" in DECODERS[name]:
            reply = DECODERS[name]["heartbeat_reply"]
            assert SIZES[reply["sum"]["type"]] == spec["message"]["heartbeat_reply"]["length"], name
    odrive = classes["odrive"]
    assert odrive["heartbeat"] == "heartbeat"
    assert "heartbeat_request" not in odrive  # an ODrive sends it unasked
    assert MANAGER["heartbeat_timeout"] == ODRIVE["heartbeat_timeout"]


def test_rover_can_runs_the_client():
    rover = REPO / "tools" / "rover"
    out = subprocess.run(
        [sys.executable, rover, "--dry-run", "can", "stop", "fr", "fl"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "ros2 run rover_can can_control stop fr fl" in out.stdout
