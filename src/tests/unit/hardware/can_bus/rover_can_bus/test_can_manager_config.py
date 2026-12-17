"""What can_manager reads agrees with the driver and the board nodes. All take their boards and
frames from configs/, so these checks guard the builder and the settings that stay in each file."""

import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from board_files import board_files
from configs_values import CONFIG, DRIVER_FILE, MANAGER_FILE, every_bus, merged, node_values

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[6]
FOLDERS = {
    "rover_can_bus": "can_bus/rover_can_bus",
    "rover_actuators": "rover_actuators",
    "rover_sensors": "rover_sensors",
}
SIZES = {"uint8": 1, "int8": 1, "uint16": 2, "int16": 2, "uint32": 4, "int32": 4, "float32": 4}


def folder(package):
    return REPO / "src" / "hardware" / FOLDERS[package]


def params(package, name, node):
    path = folder(package) / "config" / name
    return yaml.safe_load(path.read_text())[node]["ros__parameters"]


MANAGER = merged(
    yaml.safe_load(MANAGER_FILE.read_text())["can_manager"]["ros__parameters"],
    every_bus("can_manager"),
)
BUS = merged(
    yaml.safe_load(DRIVER_FILE.read_text())["can_bus"]["ros__parameters"], every_bus("can_bus")
)
# every board's settings, both halves, with what configs/ gives its two nodes
BOARDS = {
    name: values["ros__parameters"] for name, values in board_files(folder, "arm.yaml").items()
}
# a wheel board has no settings file: its frames are those of its class in configs/can/boards.yaml
for _board in CONFIG.nodes_of("wheel"):
    BOARDS[_board.name] = {
        "device": _board.name,
        "node_id": _board.node_id,
        "class": "wheel",
        **{
            _frame.name: {"type": _frame.type, "length": _frame.length}
            for _frame in CONFIG.can_class("wheel").frames
            if not _frame.name.startswith("heartbeat")
        },
    }
# a class's frames are the same for each of its boards: the first board of the class stands for it
DECODERS = {}
for _name in MANAGER["devices"]:
    DECODERS.setdefault(MANAGER["device"][_name]["class"], BOARDS[_name])
ODRIVE = DECODERS["odrive"]

# class -> side -> the manager's name of a message: its name in the decoder's file
WHEEL_NAMES = {
    side: {name: name for name in names}
    for side, names in (
        ("rx", ("sensors", "limit", "heartbeat_reply")),
        ("tx", ("motors", "heartbeat")),
    )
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
}
NAMES = {"wheel": WHEEL_NAMES, **ARM_NAMES}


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
    for name, spec in MANAGER["device"].items():
        given = BOARDS[name]
        assert (given["device"], given["node_id"]) == (name, spec["node_id"]), name
        assert given["class"] == spec["class"], name


@pytest.mark.parametrize("board_class", BUS["classes"])
def test_what_is_sent_is_what_the_driver_sends(board_class):
    spec = BUS["class"][board_class]
    assert {n: wire(m) for n, m in messages(board_class, "tx").items()} == {
        n: wire(spec[n]) for n in spec["tx"]
    }


@pytest.mark.parametrize("board_class", NAMES)
def test_the_messages_are_those_of_the_decoder(board_class):
    decoder, names = DECODERS[board_class], NAMES[board_class]
    # the heartbeat is the board node's (<board>_board): the sensor and actuator nodes read neither,
    # so they leave the decoder's file
    beat = {"heartbeat", "heartbeat_reply"}
    assert "heartbeat" not in decoder, board_class
    names = {
        s: {k: v for k, v in n.items() if k not in beat or k in decoder} for s, n in names.items()
    }
    for side in ("rx", "tx"):
        known = messages(board_class, side)
        assert {n: wire(known[n]) for n in known if n in names[side]} == {
            mine: wire(decoder[theirs]) for mine, theirs in names[side].items()
        }, side
        assert set(known) - set(names[side]) <= beat, side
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


BOARD_OF = {"wheel": "fr", "wrist": "wrist", "base": "base", "odrive": "shoulder"}


def test_the_board_node_asks_with_a_frame_the_driver_passes_and_reads_one_the_manager_counts():
    classes = MANAGER["class"]
    for name in NAMES:
        node = node_values(f"{BOARD_OF[name]}_board")
        request, reply = node["heartbeat.request"], node["heartbeat.reply"]
        assert request == "heartbeat" and reply == "heartbeat_reply", name
        # the driver passes the request as a tx message of the class, the manager counts the reply
        assert wire(BUS["class"][name][request]) == (
            node[f"tx.{request}.type"],
            node[f"tx.{request}.length"],
        ), name
        assert wire(classes[name]["message"][reply]) == (
            node[f"rx.{reply}.type"],
            node[f"rx.{reply}.length"],
        ), name
        assert node["heartbeat.period"] < node["heartbeat.timeout"], name
        # the reply is as wide as the sum the node reads
        assert SIZES[node[f"rx.{reply}.field.sum.type"]] <= node[f"rx.{reply}.length"], name
    for name in classes:
        assert "heartbeat" not in classes[name] and "heartbeat_request" not in classes[name]
    odrive = node_values("shoulder_board")
    assert odrive["heartbeat.reply"] == "heartbeat" and "heartbeat.request" not in odrive
    assert wire(classes["odrive"]["message"]["heartbeat"]) == (
        odrive["rx.heartbeat.type"],
        odrive["rx.heartbeat.length"],
    )


def test_rover_can_runs_the_client():
    rover = REPO / "tools" / "rover"
    out = subprocess.run(
        [sys.executable, rover, "--dry-run", "can", "stop", "fr", "fl"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "ros2 run rover_can_bus can_control stop fr fl" in out.stdout
