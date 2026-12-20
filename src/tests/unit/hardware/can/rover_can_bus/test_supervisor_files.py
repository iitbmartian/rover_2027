"""The files of can_supervisor agree with its code: settings, names, aggregator groups, and the
buses, boards and layouts that rover_configs writes for it."""

import re
from pathlib import Path

import pytest
import yaml
from configs_values import node_values

REPO = Path(__file__).resolve().parents[6]
pytestmark = pytest.mark.unit

CONFIG = REPO / "configs" / "can"
TOPICS = CONFIG / "names.yaml"
PACKAGE = REPO / "src" / "hardware" / "can" / "rover_can_bus"
READER = PACKAGE / "src" / "can_supervisor" / "supervisor_parameters.cpp"
# read by the node, given by the launch from driver.yaml
FROM_LAUNCH = {"irq_priority"}
# read by the node, held in names.yaml
NAMES = {"status_topic", "control_service", "snapshot_service"}
# read by the node, the topics of a board: defaults.topics of boards.yaml, written by rover_configs
BOARD_TOPICS = {"rx_topic", "tx_topic", "health_topic"}
# the helper of SupervisorParameters that reads a name, and the type it reads
KINDS = {"seconds": float, "flag": bool, "count": int, "text": str, "required<std::string>": str}


def block(path, name):
    return yaml.safe_load(path.read_text(encoding="utf-8"))[name]["ros__parameters"]


def read_names():
    """{name: python type} of every parameter SupervisorParameters::read declares."""
    code = READER.read_text(encoding="utf-8")
    found = {}
    for helper, kind in KINDS.items():
        for name in re.findall(rf'{re.escape(helper)}\(\s*"(\w+)"', code):
            found[name] = kind
    found.update(dict.fromkeys(re.findall(r'required<int64_t>\(\s*"(\w+)"', code), int))
    return found


def test_the_settings_file_holds_every_setting_the_node_reads_and_no_other():
    read = set(read_names())
    assert read, "the reader was not found"
    assert (
        set(block(CONFIG / "supervisor.yaml", "can_supervisor"))
        == read - NAMES - BOARD_TOPICS - FROM_LAUNCH
    )


def test_the_names_the_node_reads_are_in_the_topics_file():
    names = block(TOPICS, "can_supervisor")
    assert sorted(names) == ["control_service", "snapshot_service", "status_topic"]
    assert set(names) == NAMES


def test_the_topics_of_a_board_are_written_from_boards_yaml_not_held_in_the_topics_file():
    held = yaml.safe_load(TOPICS.read_text(encoding="utf-8"))
    assert "/**" not in held
    written = node_values("can_supervisor")
    patterns = [written[key] for key in sorted(BOARD_TOPICS)]
    names = [name for item in held.values() for name in item["ros__parameters"].values()]
    assert not [name for name in names if name in patterns]
    assert {key: written[key] for key in sorted(BOARD_TOPICS)} == {
        "health_topic": "hw/{device}/health",
        "rx_topic": "can/{device}/rx",
        "tx_topic": "can/{device}/tx",
    }


def test_a_setting_has_the_type_the_node_declares():
    """A ROS parameter has one type: a number the node reads as a double is a float in the file."""
    values = block(CONFIG / "supervisor.yaml", "can_supervisor")
    kinds = read_names()
    for name, value in values.items():
        kind = kinds[name]
        assert isinstance(value, kind) and (kind is bool or not isinstance(value, bool)), name


def test_can_status_is_sent_again_at_least_once_a_second():
    """A volatile subscriber, as a dashboard or the system flow check, hears it within a second."""
    values = block(CONFIG / "supervisor.yaml", "can_supervisor")
    assert values["status_rate"] >= 1.0


def test_the_buses_follow_buses_yaml_and_the_manager_blocks_of_the_names_file():
    written = node_values("can_supervisor")
    assert written["bus_names"] == ["can0", "can1"]
    first, second = written["bus"]["can0"], written["bus"]["can1"]
    assert (first["driver"], first["manager"]) == ("can_bus_can0", "can_manager_can0")
    assert (first["health_topic"], first["control_service"]) == (
        "can/can0/health",
        "can/can0/control",
    )
    assert first["get_state_service"] == "can_bus_can0/get_state"
    assert (second["driver"], second["manager"]) == ("can_bus_can1", "can_manager_can1")
    assert second["health_topic"] == "can/can1/health"
    assert second["change_state_service"] == "can_bus_can1/change_state"
    assert first["boards"] == ["fr", "fl", "br", "bl"]
    assert second["boards"] == ["wrist", "shoulder", "elbow", "base", "gripper"]
    assert (first["interface"], first["bitrate"], first["txqueuelen"]) == ("can0", 500000, 4)


def test_the_layouts_of_the_classes_are_written_for_the_board_collector():
    written = node_values("can_supervisor")
    assert written["devices"][:2] == ["fr", "fl"]
    assert written["device"]["wrist"] == {"node_id": 9, "class": "stm32"}
    stm32 = written["class"]["stm32"]
    assert stm32["heartbeat"] == "heartbeat_reply"
    assert stm32["restarted_bit"] == 0
    sensors = stm32["frame"]["motor1_sensors"]
    assert sensors["direction"] == "rx" and "motor1_sensors" in stm32["frames"]
    # one flat key per value, field.<name>.<key>, so a dot in a field name stays in its key
    assert all(f"field.{name}.offset" in sensors for name in sensors["fields"])
    assert all(isinstance(sensors[f"field.{name}.scale"], float) for name in sensors["fields"])
    assert "field.servo.offset" in written["class"]["stm32_servo"]["frame"]["motors"]


def test_every_status_row_is_in_exactly_one_group_of_the_aggregator_file():
    analyzers = yaml.safe_load((CONFIG / "aggregator.yaml").read_text(encoding="utf-8"))
    groups = analyzers["analyzers"]["ros__parameters"]["can"]["analyzers"]
    # the names CanSummary gives its rows, see src/can_supervisor/status/can_summary.cpp
    rows = [
        "can_supervisor: bus can0",
        "can_supervisor: board fr",
        "can_supervisor: system",
        "can_supervisor: overall",
    ]
    for row in rows:
        found = [
            name
            for name, group in groups.items()
            if any(row.startswith(word) for word in group["contains"])
        ]
        assert len(found) == 1, row
