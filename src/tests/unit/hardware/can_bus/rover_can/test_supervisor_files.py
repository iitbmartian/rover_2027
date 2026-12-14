"""The files of can_supervisor agree with its code: settings, names, aggregator groups, watches."""

import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
from rover_can_supervisor import setting_names  # noqa: E402
from rover_can_supervisor.bus_watch import BusWatches  # noqa: E402
from rover_can_supervisor.status.can_summary import CanSummary  # noqa: E402
from rover_configs import ConfigLoader  # noqa: E402
from supervisor_readings import bus  # noqa: E402

pytestmark = pytest.mark.unit

CONFIG = REPO / "src" / "hardware" / "can_bus" / "rover_can" / "config"
TOPICS = CONFIG / "can_topics.yaml"
# given by the launch for the one launch it belongs to, so the shipped file leaves them out
FROM_LAUNCH = {"topics_file", "driver_file"}


def block(path, name):
    return yaml.safe_load(path.read_text(encoding="utf-8"))[name]["ros__parameters"]


def test_the_settings_file_holds_every_setting_the_node_reads_and_no_other():
    kinds = ("NUMBERS", "COUNTS", "SWITCHES", "TEXTS")
    read = {name for kind in kinds for name in getattr(setting_names, kind)}
    assert set(block(CONFIG / "can_supervisor.yaml", "can_supervisor")) == read - FROM_LAUNCH


def test_the_names_the_node_reads_are_in_the_topics_file():
    names = block(TOPICS, "can_supervisor")
    assert sorted(names) == sorted(set(setting_names.NAMES) - {"rx_topic", "tx_topic"})
    shared = yaml.safe_load(TOPICS.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    assert {"rx_topic", "tx_topic"} <= set(shared)


def test_a_setting_that_is_a_number_is_one_in_the_file():
    values = block(CONFIG / "can_supervisor.yaml", "can_supervisor")
    for name in (*setting_names.NUMBERS, *setting_names.COUNTS):
        assert isinstance(values[name], int | float) and not isinstance(values[name], bool), name
    for name in setting_names.SWITCHES:
        assert isinstance(values[name], bool), name


def test_can_status_is_sent_again_at_least_once_a_second():
    """A volatile subscriber, as a dashboard or the system flow check, hears it within a second."""
    values = block(CONFIG / "can_supervisor.yaml", "can_supervisor")
    assert values["status_rate"] >= 1.0


def test_the_watches_follow_buses_yaml_and_the_manager_blocks_of_the_names_file():
    config = ConfigLoader(REPO / "configs").load()
    first, second = BusWatches(config, TOPICS).of("")
    assert (first.bus, first.driver, first.manager) == ("can0", "can_bus_can0", "can_manager_can0")
    assert (first.health_topic, first.control_service) == ("can/can0/health", "can/can0/control")
    assert first.get_state_service == "can_bus_can0/get_state"
    assert (second.bus, second.driver, second.manager) == (
        "can1",
        "can_bus_can1",
        "can_manager_can1",
    )
    assert second.health_topic == "can/can1/health"
    assert second.change_state_service == "can_bus_can1/change_state"
    assert first.boards == ("fr", "fl", "br", "bl")
    assert second.boards == ("wrist", "shoulder", "elbow", "base", "gripper")


def test_one_bus_is_picked_by_name_and_a_wrong_one_is_refused():
    config = ConfigLoader(REPO / "configs").load()
    watches = BusWatches(config, TOPICS)
    assert [w.bus for w in watches.of("can1")] == ["can1"]
    with pytest.raises(ValueError, match="no boards on bus can9"):
        watches.of("can9")


def test_every_status_row_is_in_exactly_one_group_of_the_aggregator_file():
    analyzers = yaml.safe_load((CONFIG / "can_aggregator.yaml").read_text(encoding="utf-8"))
    groups = analyzers["analyzers"]["ros__parameters"]["can"]["analyzers"]
    rows = CanSummary("can_supervisor").rows([bus("can0", ["fr"])], None, "")
    for row in rows:
        found = [
            name
            for name, group in groups.items()
            if any(row.name.startswith(word) for word in group["contains"])
        ]
        assert len(found) == 1, row.name
