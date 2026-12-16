"""rover_configs: the loader, the parameters it builds for rover_can_bus and the board nodes, and
the consistency check."""

import dataclasses
import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
EXAMPLES = REPO / "src/tests/unit/config/rover_configs/frame_examples.yaml"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import (  # noqa: E402
    CanParameters,
    ConfigError,
    ConfigLoader,
    ConsistencyCheck,
    NodeParameters,
)
from rover_configs.loader import Section  # noqa: E402

pytestmark = pytest.mark.unit
ARM = ("wrist", "shoulder", "elbow", "base", "gripper")
WHEELS = ("fr", "fl", "br", "bl")


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(CONFIGS).load()


@pytest.fixture
def copy(tmp_path):
    shutil.copytree(CONFIGS / "can", tmp_path / "can")
    shutil.copytree(CONFIGS / "boards", tmp_path / "boards")
    return tmp_path


def edit(path, old, new):
    text = path.read_text()
    assert old in text
    path.write_text(text.replace(old, new, 1))


# ---- loader


def test_the_split_of_the_boards_over_the_buses(config):
    assert tuple(n.name for n in config.nodes_on("can0")) == WHEELS
    assert tuple(n.name for n in config.nodes_on("can1")) == ARM


def test_values_are_frozen(config):
    with pytest.raises(dataclasses.FrozenInstanceError):
        config.node("fr").node_id = 5


def test_a_section_lists_its_keys_in_file_order():
    section = Section("can/nodes.yaml", {"fr": {"node_id": 1}, "fl": {"node_id": 2}})
    assert list(section.keys()) == list(section) == ["fr", "fl"]


def test_the_bus_id_of_a_frame(config):
    assert config.can_id("fl", "motors") == 2 << 5 | 9


@pytest.mark.parametrize("example", yaml.safe_load(EXAMPLES.read_text())["examples"])
def test_the_final_wheel_frames_match_the_byte_examples(config, example):
    frame = config.can_class("wheel").frame(example["message"])
    assert frame.encode(**example["values"]).hex() == example["data"]


def test_a_field_reads_and_writes_its_bytes(config):
    sensors = config.can_class("wheel").frame("sensors")
    data = sensors.encode(
        drive_current=1.25, steer_current=-0.5, drive_velocity=6.7, steer_angle=0.5
    )
    assert data.hex() == "7d00ceff2c1a8813"
    assert sensors.decode(bytes.fromhex("0080008000800080"))["steer_angle"] is None


def test_unconfirmed_values_are_none_and_listed(config):
    assert config.node("wrist").chip is None and config.node("wrist").crystal_hz is None
    assert config.node("fr").chip == "stm32f401ccu"  # from the team's wheel firmware
    assert config.bus("can0").crystal_hz == 16000000  # read from the Pi
    assert ("boards/fr.yaml", "steer_zero") in config.unconfirmed
    assert ("can/classes/wheel.yaml", "settings.drive_counts_per_motor_rev") in config.unconfirmed


def test_a_missing_value_names_the_file_and_key(copy):
    edit(copy / "can" / "classes" / "wrist.yaml", "    type: 18\n", "")
    with pytest.raises(ConfigError, match=r"wrist\.yaml: frames\.motors\.type is missing"):
        ConfigLoader(copy).load()


def test_a_duplicated_key_is_refused(copy):
    edit(
        copy / "can" / "nodes.yaml", "  fl: ", "  fr: {node_id: 5, bus: can0, class: wheel}\n  fl: "
    )
    with pytest.raises(ConfigError, match=r"nodes\.yaml: fr is given twice"):
        ConfigLoader(copy).load()


def test_a_missing_board_file_is_refused(copy):
    (copy / "boards" / "elbow.yaml").unlink()
    with pytest.raises(ConfigError, match=r"elbow\.yaml"):
        ConfigLoader(copy).load()


def test_an_unknown_class_is_refused(copy):
    edit(copy / "can" / "nodes.yaml", "class: base", "class: drill")
    with pytest.raises(ConfigError, match="drill"):
        ConfigLoader(copy).load()


# ---- rover_can_bus parameters

HEARTBEAT_ARM = ("wrist", "base", "gripper")


def test_the_drive_bus_carries_the_wheel_frames(config):
    driver = CanParameters(config).can_bus("can0")
    assert {
        k: driver[k] for k in ("channel", "bitrate", "restart_ms", "txqueuelen", "id_shift")
    } == {
        "channel": "can0",
        "bitrate": 500000,
        "restart_ms": 100,
        "txqueuelen": 4,
        "id_shift": 5,
    }
    assert driver["devices"] == list(WHEELS)
    assert driver["device"]["bl"] == {"node_id": 4, "class": "wheel"}
    wheel = driver["class"]["wheel"]
    assert wheel["tx"] == ["motors", "heartbeat"]
    assert wheel["motors"] == {"type": 9, "kind": "command", "length": 5, "safe": [0] * 5}


def test_the_payload_bus_carries_the_arm_classes(config):
    driver = CanParameters(config).can_bus("can1")
    assert driver["channel"] == "can1"
    assert driver["devices"] == list(ARM)
    assert driver["classes"] == ["wrist", "odrive", "base", "gripper"]
    odrive = driver["class"]["odrive"]
    assert odrive["estop"] == {"type": 2, "kind": "stop", "length": 0, "cancels": ["input_vel"]}
    assert odrive["input_vel"]["at_start"] is False
    manager = CanParameters(config).can_manager("can1")["class"]["odrive"]
    assert "heartbeat_request" not in manager and manager["heartbeat"] == "heartbeat"
    assert manager["message"]["heartbeat"] == {"type": 1, "length": 6}


def test_can_bus_sends_the_heartbeat_of_every_class_that_has_one(config):
    arm = CanParameters(config).can_bus("can1")["class"]
    drive = CanParameters(config).can_bus("can0")["class"]
    for name, beat in (
        ("wheel", drive["wheel"]["heartbeat"]),
        *((c, arm[c]["heartbeat"]) for c in HEARTBEAT_ARM),
    ):
        frame = config.can_class(name).frame("heartbeat")
        assert beat["message"] == "heartbeat"
        assert beat["period"] == frame.period == 0.1
        assert beat["value_max"] == config.can_class(name).settings["heartbeat_value_max"]
        assert beat["first"] == {"offset": 0, "type": "uint8"}
        assert beat["second"]["offset"] == 1
        assert beat["type"] == frame.type  # the frame's own entry is still there
    assert "message" not in arm["odrive"].get("heartbeat", {})


def test_only_the_gripper_is_sent_heartbeats_while_it_streams(config):
    classes = CanParameters(config).can_bus("can1")["class"]
    gripper = classes["gripper"]["heartbeat"]
    feedback = config.can_class("gripper").frame("feedback")
    assert gripper["while_type"] == feedback.type == 2
    assert gripper["while_timeout"] == feedback.timeout == 0.5
    for name in ("wrist", "base"):
        assert classes[name]["heartbeat"]["while_type"] == -1


def test_a_board_that_sends_events_has_its_own_tx_depth_and_the_wheels_use_the_default(config):
    parameters = CanParameters(config)
    arm = parameters.can_bus("can1")["device"]
    assert {name: arm[name].get("tx_depth") for name in ARM} == {
        "wrist": None,
        "shoulder": 4,
        "elbow": 4,
        "base": None,
        "gripper": 4,
    }
    assert all("tx_depth" not in d for d in parameters.can_bus("can0")["device"].values())
    # only the driver has a tx topic per board
    assert all("tx_depth" not in d for d in parameters.can_manager("can1")["device"].values())


def test_the_driver_default_is_latest_wins():
    driver = yaml.safe_load((CONFIGS / "can" / "driver.yaml").read_text())
    assert driver["can_bus"]["ros__parameters"]["tx_depth"] == 1


def test_each_bus_has_its_own_driver_and_manager(config):
    nodes = NodeParameters(config).nodes()
    assert nodes["can_manager_can1"]["driver_node"] == "can_bus_can1"
    assert nodes["can_manager_can0"]["driver_node"] == "can_bus_can0"
    assert nodes["can_bus_can0"]["devices"] == list(WHEELS)


def test_board_nodes_get_layouts_and_board_values(config):
    nodes = NodeParameters(config).nodes()
    wrist = nodes["wrist_actuator"]
    assert wrist["node_id"] == 9 and wrist["command"]["pwm_max"] == 255
    assert wrist["id_shift"] == 5 and wrist["class"] == "wrist"
    assert wrist["command"]["vel_r"]["pwm"] == {"offset": 3, "type": "uint8", "scale": 1.0}
    assert "heartbeat" not in wrist  # can_bus sends it
    assert nodes["fl_sensor"]["sensors"]["steer_angle"]["offset"] == 6
    assert nodes["gripper_actuator"]["command"]["servo"]["max_value"] == 255
    assert nodes["shoulder_actuator"]["gear_ratio"] == 100.0
    assert nodes["elbow_actuator"]["gear_ratio"] == 50.0
    assert "length" not in nodes["elbow_sensor"]["heartbeat"]


def test_every_board_node_names_its_class(config):
    nodes = NodeParameters(config).nodes()
    for board in config.nodes:
        for side in ("sensor", "actuator"):
            assert nodes[f"{board.name}_{side}"]["class"] == board.class_name


def test_the_nodes_are_named_for_the_board(copy):
    edit(copy / "can" / "nodes.yaml", "  wrist: {", "  wrist2: {")
    (copy / "boards" / "wrist.yaml").rename(copy / "boards" / "wrist2.yaml")
    edit(copy / "boards" / "wrist2.yaml", "board: wrist", "board: wrist2")
    nodes = NodeParameters(ConfigLoader(copy).load()).nodes()
    assert "wrist_actuator" not in nodes and "wrist_sensor" not in nodes
    assert nodes["wrist2_actuator"]["device"] == "wrist2"
    assert nodes["wrist2_sensor"]["device"] == "wrist2"


def test_whole_numbers_of_a_board_file_reach_the_node_as_floats(copy):
    boards = copy / "boards"
    edit(boards / "shoulder.yaml", "gear_ratio: 100.0", "gear_ratio: 100")
    edit(boards / "shoulder.yaml", "zero_offset_turns: 0.0", "zero_offset_turns: 2")
    edit(boards / "gripper.yaml", "pwm_max: 255", "pwm_max: 255.0")
    nodes = NodeParameters(ConfigLoader(copy).load()).nodes()
    shoulder, elbow = nodes["shoulder_actuator"], nodes["elbow_actuator"]
    ratios = [shoulder["gear_ratio"], elbow["gear_ratio"]]
    offsets = [shoulder["zero_offset_turns"], elbow["zero_offset_turns"]]
    assert ratios == [100.0, 50.0] and all(isinstance(r, float) for r in ratios)
    assert offsets[0] == 2.0 and all(isinstance(o, float) for o in offsets)
    command = nodes["gripper_actuator"]["command"]
    assert command["pwm_max"] == 255 and isinstance(command["pwm_max"], int)
    assert all(isinstance(command["servo"][k], int) for k in ("min_value", "max_value"))


@pytest.mark.parametrize(
    "board,old,new,named",
    [
        ("shoulder", "gear_ratio: 100.0", "gear_ratio: fast", "boards/shoulder.yaml: gear_ratio"),
        ("wrist", "pwm_max: 255", "pwm_max: 25.5", "boards/wrist.yaml: pwm_max"),
        ("gripper", "min_value: 0", "min_value: true", "boards/gripper.yaml: servo.min_value"),
    ],
)
def test_a_board_value_that_is_no_number_stops_the_build_and_names_the_file(
    copy, board, old, new, named
):
    edit(copy / "boards" / f"{board}.yaml", old, new)
    with pytest.raises(ConfigError, match=named):
        NodeParameters(ConfigLoader(copy).load()).nodes()


def test_a_bus_without_boards_is_refused(config):
    with pytest.raises(ConfigError, match="can9"):
        CanParameters(config).can_bus("can9")


# ---- consistency


def test_the_repository_configs_are_consistent(config):
    assert ConsistencyCheck(config).problems() == []


@pytest.mark.parametrize(
    "old,new,named",
    [
        ("heartbeat_request: heartbeat\n", "", "heartbeat_while needs a heartbeat_request"),
        ("heartbeat_while: feedback", "heartbeat_while: motors", "motors is not an rx frame"),
        ("    timeout: 0.5 ", "    # no timeout ", "feedback has no timeout"),
    ],
)
def test_a_heartbeat_while_that_cannot_be_judged_is_found(copy, old, new, named):
    edit(copy / "can" / "classes" / "gripper.yaml", old, new)
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any(p.startswith("gripper:") and named in p for p in found), found


def test_a_node_id_used_twice_on_a_bus_is_found(copy):
    edit(copy / "can" / "nodes.yaml", "node_id: 8", "node_id: 9")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("node_id 9" in p and "can1" in p for p in found)


def test_the_same_node_id_on_two_buses_is_fine(copy):
    edit(copy / "can" / "nodes.yaml", "node_id: 6", "node_id: 1")
    assert ConsistencyCheck(ConfigLoader(copy).load()).problems() == []


def test_a_frame_longer_than_8_bytes_is_found(copy):
    edit(copy / "can" / "classes" / "wrist.yaml", "length: 8", "length: 9")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("wrist" in p and "8 bytes" in p for p in found)


def test_a_field_outside_its_frame_is_found(copy):
    edit(copy / "can" / "classes" / "base.yaml", "current: {offset: 4", "current: {offset: 5")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("current" in p and "leaves" in p for p in found)


def test_a_marker_outside_the_field_range_is_found(copy):
    edit(copy / "can" / "classes" / "wheel.yaml", "invalid: -32768}", "invalid: 40000}")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("drive_current" in p and "invalid" in p for p in found)


def test_safe_bytes_of_another_length_are_found(copy):
    edit(copy / "can" / "classes" / "gripper.yaml", "safe: [0, 128, 0]", "safe: [0, 128]")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("gripper" in p and "safe" in p for p in found)


def test_a_cancel_of_an_unknown_frame_is_found(copy):
    edit(copy / "can" / "classes" / "odrive.yaml", "cancels: [input_vel]", "cancels: [nothing]")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("nothing" in p for p in found)
