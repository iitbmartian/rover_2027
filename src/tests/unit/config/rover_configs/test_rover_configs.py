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
    shutil.copytree(CONFIGS / "arm", tmp_path / "arm")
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
    section = Section("can/boards.yaml", {"fr": {"node_id": 1}, "fl": {"node_id": 2}})
    assert list(section.keys()) == list(section) == ["fr", "fl"]


def test_the_bus_id_of_a_frame(config):
    assert config.can_id("fl", "motors") == 2 << 5 | 9


@pytest.mark.parametrize("example", yaml.safe_load(EXAMPLES.read_text())["examples"])
def test_the_stm32_frames_match_the_byte_examples(config, example):
    frame = config.can_class("stm32").frame(example["message"])
    assert frame.encode(**example["values"]).hex() == example["data"]


def test_a_field_reads_and_writes_its_bytes(config):
    sensors = config.can_class("stm32").frame("motor1_sensors")
    values = {
        "motor1.board_time": 42,
        "motor1.limit1": 1,
        "motor1.limit2": 0,
        "motor1.current": 125,
        "motor1.encoder": 4660,
        "motor1.magnetic_encoder": 1100,
        "motor1.imu.gyro_rate": 0.545415,
    }
    assert sensors.encode(**values).hex() == "6a7d34124c04f401"
    unknown = sensors.decode(bytes.fromhex("00000000ffff0080"))
    assert unknown["motor1.magnetic_encoder"] is None
    assert unknown["motor1.imu.gyro_rate"] is None


def test_unconfirmed_values_are_none_and_listed(config):
    assert config.node("wrist").chip is None and config.node("wrist").crystal_hz is None
    assert config.node("fr").chip == "stm32f401ccu"  # from the team's wheel firmware
    assert config.bus("can0").crystal_hz == 16000000  # read from the Pi
    assert ("can/boards.yaml", "boards.wrist.chip") in config.unconfirmed
    assert ("can/boards.yaml", "boards.gripper.crystal_hz") in config.unconfirmed


def test_a_missing_value_names_the_file_and_key(copy):
    motors = "      motors:\n        direction: tx\n"
    edit(copy / "can" / "boards.yaml", motors + "        type: 9\n", motors)
    match = r"boards\.yaml: classes\.stm32\.frames\.motors\.type is missing"
    with pytest.raises(ConfigError, match=match):
        ConfigLoader(copy).load()


def test_a_duplicated_key_is_refused(copy):
    edit(
        copy / "can" / "boards.yaml",
        "  fl:\n    class",
        "  fr:\n    class: stm32\n  fl:\n    class",
    )
    with pytest.raises(ConfigError, match=r"boards\.yaml: fr is given twice"):
        ConfigLoader(copy).load()


def test_a_board_without_a_class_is_refused(copy):
    edit(copy / "can" / "boards.yaml", "  base:\n    class: stm32\n", "  base:\n")
    with pytest.raises(ConfigError, match=r"boards\.base\.class is missing"):
        ConfigLoader(copy).load()


def test_an_unknown_class_is_refused(copy):
    edit(
        copy / "can" / "boards.yaml",
        "    class: stm32\n    node_id: 5",
        "    class: drill\n    node_id: 5",
    )
    with pytest.raises(ConfigError, match="drill"):
        ConfigLoader(copy).load()


# ---- rover_can_bus parameters

HEARTBEAT_ARM = ("stm32", "stm32_servo")


def test_the_drive_bus_carries_the_stm32_frames(config):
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
    assert driver["device"]["bl"] == {"node_id": 4, "class": "stm32", "tx_depth": 4}
    wheel = driver["class"]["stm32"]
    assert wheel["tx"] == ["motors", "heartbeat"]
    assert wheel["motors"] == {"type": 9, "kind": "command", "length": 5, "safe": [0] * 5}


def test_the_payload_bus_carries_the_arm_classes(config):
    driver = CanParameters(config).can_bus("can1")
    assert driver["channel"] == "can1"
    assert driver["devices"] == list(ARM)
    assert driver["classes"] == ["stm32", "odrive", "stm32_servo"]
    odrive = driver["class"]["odrive"]
    assert odrive["controller_mode"]["cancels"] == ["input_vel"]
    assert "estop" not in odrive
    assert odrive["input_vel"]["at_start"] is False
    assert driver["class"]["stm32_servo"]["motors"]["length"] == 6
    manager = CanParameters(config).can_manager("can1")["class"]["odrive"]
    assert "heartbeat" not in manager and "heartbeat_request" not in manager
    assert manager["message"]["heartbeat"] == {"type": 1, "length": 6}


def test_can_bus_sends_no_heartbeat_but_its_frame_stays_a_tx_message(config):
    arm = CanParameters(config).can_bus("can1")["class"]
    drive = CanParameters(config).can_bus("can0")["class"]
    for name, found in (("stm32", drive["stm32"]), *((c, arm[c]) for c in HEARTBEAT_ARM)):
        frame = config.can_class(name).frame("heartbeat")
        assert found["heartbeat"] == {"type": frame.type, "kind": "command", "length": 2}
    manager = CanParameters(config).can_manager("can0")["class"]["stm32"]
    assert "heartbeat" not in manager and "heartbeat_request" not in manager


def test_the_driver_keeps_the_tx_history_each_board_node_publishes_with(config):
    parameters = CanParameters(config)
    for bus in ("can0", "can1"):
        for name, device in parameters.can_bus(bus)["device"].items():
            assert device["tx_depth"] == config.node(name).tx_depth
    # a heartbeat request sent just before a command is not overwritten by it
    assert all(node.tx_depth >= 2 for node in config.nodes)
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


def test_every_board_has_its_board_node_and_no_other(config):
    nodes = NodeParameters(config).nodes()
    for board in config.nodes:
        assert f"{board.name}_board" in nodes
    assert not [n for n in nodes if n.endswith(("_sensor", "_actuator"))]


def test_the_nodes_are_named_for_the_board(copy):
    edit(
        copy / "can" / "boards.yaml",
        "  shoulder:\n    class: odrive",
        "  shoulder2:\n    class: odrive",
    )
    nodes = NodeParameters(ConfigLoader(copy).load()).nodes()
    assert "shoulder_board" not in nodes
    assert "shoulder2_board" in nodes


def test_a_bus_without_boards_is_refused(config):
    with pytest.raises(ConfigError, match="can9"):
        CanParameters(config).can_bus("can9")


# ---- consistency


def test_the_repository_configs_are_consistent(config):
    assert ConsistencyCheck(config).problems() == []


def test_a_node_id_used_twice_on_a_bus_is_found(copy):
    edit(copy / "can" / "boards.yaml", "node_id: 10", "node_id: 9")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("node_id 9" in p and "can1" in p for p in found)


def test_the_same_node_id_on_two_buses_is_fine(copy):
    edit(copy / "can" / "boards.yaml", "node_id: 6", "node_id: 1")
    assert ConsistencyCheck(ConfigLoader(copy).load()).problems() == []


def test_a_frame_longer_than_8_bytes_is_found(copy):
    edit(
        copy / "can" / "boards.yaml",
        "        type: 9\n        length: 5\n",
        "        type: 9\n        length: 9\n",
    )
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("stm32" in p and "8 bytes" in p for p in found)


def test_a_field_outside_its_frame_is_found(copy):
    edit(copy / "can" / "boards.yaml", "motor1.current: {offset: 1", "motor1.current: {offset: 8")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("current" in p and "leaves" in p for p in found)


def test_a_marker_outside_the_field_range_is_found(copy):
    edit(copy / "can" / "boards.yaml", "invalid: 65535,", "invalid: 70000,")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("magnetic_encoder" in p and "invalid" in p for p in found)


def test_safe_bytes_of_another_length_are_found(copy):
    edit(copy / "can" / "boards.yaml", "safe: [0, 0, 0, 0, 0, 0]", "safe: [0, 0]")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("stm32_servo" in p and "safe" in p for p in found)


def test_a_cancel_of_an_unknown_frame_is_found(copy):
    edit(copy / "can" / "boards.yaml", "cancels: [input_vel]", "cancels: [nothing]")
    found = ConsistencyCheck(ConfigLoader(copy).load()).problems()
    assert any("nothing" in p for p in found)
