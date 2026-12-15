"""What can_manager reads agrees with the driver and the board nodes. All take their boards and
frames from configs/, so these checks guard the builder and the settings that stay in each file."""

import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from board_files import board_files
from configs_values import DRIVER_FILE, MANAGER_FILE, every_bus, merged, node_values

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
# the settings of the boards that still have a sensor and an actuator node, the ODrives, both
# halves, with what configs/ gives the two nodes
BOARDS = {
    name: values["ros__parameters"] for name, values in board_files(folder, "arm.yaml").items()
}
ODRIVE = BOARDS["shoulder"]  # a class's frames are the same for each of its boards


def messages(board_class, side):
    spec = MANAGER["class"][board_class]
    return {name: spec["message"][name] for name in spec[side]}


def wire(message):
    return message["type"], message["length"]


def test_the_boards_are_those_of_the_driver():
    assert MANAGER["devices"] == BUS["devices"]
    assert MANAGER["classes"] == BUS["classes"]
    for name in BUS["devices"]:
        mine, theirs = MANAGER["device"][name], BUS["device"][name]
        assert (mine["node_id"], mine["class"]) == (theirs["node_id"], theirs["class"]), name
    assert (MANAGER["id_shift"], MANAGER["bitrate"]) == (BUS["id_shift"], BUS["bitrate"])


def test_the_node_ids_are_those_of_the_decoders():
    for name, spec in MANAGER["device"].items():
        if name not in BOARDS:  # the board nodes of rover_can_boards are tested with them
            continue
        given = BOARDS[name]
        assert (given["device"], given["node_id"]) == (name, spec["node_id"]), name
        assert given["class"] == spec["class"], name


@pytest.mark.parametrize("board_class", BUS["classes"])
def test_what_is_sent_is_what_the_driver_sends(board_class):
    spec = BUS["class"][board_class]
    assert {n: wire(m) for n, m in messages(board_class, "tx").items()} == {
        n: wire(spec[n]) for n in spec["tx"]
    }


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
    for name in BOARD_OF:
        if name == "odrive":
            continue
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
