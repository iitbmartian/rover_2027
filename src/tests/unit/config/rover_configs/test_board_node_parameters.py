"""The parameter file of each board node, <board>_board, from boards.yaml."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.board_node_parameters import BoardNodeParameters, program  # noqa: E402
from rover_configs.config_error import ConfigError  # noqa: E402
from rover_configs.loader import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
ARM = ("wrist", "base", "shoulder", "elbow")


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(REPO / "configs").load()


@pytest.fixture(scope="module")
def nodes(config):
    return BoardNodeParameters(config).nodes()


def test_every_board_has_a_node(nodes):
    assert sorted(nodes) == sorted(f"{b}_board" for b in (*WHEELS, *ARM))


@pytest.mark.parametrize("board", (*WHEELS, *ARM))
def test_a_node_names_its_board_topics_and_depths(nodes, board):
    found = nodes[f"{board}_board"]
    assert found["board"] == board
    assert found["rx_topic"] == f"can/{board}/rx"
    assert found["tx_topic"] == f"can/{board}/tx"
    assert found["health_topic"] == f"hw/{board}/health"
    assert found["diagnostics_topic"] == "diagnostics"
    assert found["rx_depth"] == 1000
    assert (found["diagnostics_rate"], found["health_period"]) == (2.0, 0.5)


def test_a_wheel_is_asked_and_judged_by_its_reply_status_and_ready_rules(nodes, config):
    found = nodes["fr_board"]
    assert found["node_id"] == config.node("fr").node_id == 1
    assert found["heartbeat.request"] == "heartbeat"
    assert (found["heartbeat.period"], found["heartbeat.timeout"]) == (0.1, 0.2)
    assert found["heartbeat.value_max"] == 252
    assert found["rx.heartbeat_reply.type"] == 6
    assert found["rx.heartbeat_reply.length"] == 8
    assert found["rx.heartbeat_reply.field.config_hash.offset"] == 4
    assert found["rx.heartbeat_reply.field.sum.type"] == "uint16"
    assert found["tx.heartbeat.type"] == 2 and found["tx.heartbeat.length"] == 2
    assert found["tx.heartbeat.field.second.offset"] == 1
    assert found["status.field"] == "heartbeat_reply.state"
    assert found["status.names"][0] == "restarted" and len(found["status.names"]) == 6
    assert found["ready.conditions"] == ["protocol", "configuration", "fresh_start"]
    assert found["ready.protocol.equals"] == 1
    assert found["ready.fresh_start.status"] == "restarted"
    assert found["ready.fresh_start.clear"] is True


def test_the_config_hash_is_left_to_the_launch(nodes, config):
    assert "ready.configuration.equals" not in nodes["fr_board"]
    parameters = BoardNodeParameters(config)
    assert parameters.hashed("fr") == ["ready.configuration.equals"]
    assert parameters.hashed("wrist") == []


@pytest.mark.parametrize("board", ("wrist", "base"))
def test_a_wrist_or_base_is_asked_and_has_no_status_or_ready_rules(nodes, board):
    found = nodes[f"{board}_board"]
    assert found["heartbeat.value_max"] == 255 and found["heartbeat.timeout"] == 0.2
    assert [k for k in found if k.startswith(("status.", "ready."))] == []


def test_an_odrive_sends_its_heartbeat_unasked(nodes):
    found = nodes["shoulder_board"]
    assert found["heartbeat.reply"] == "heartbeat" and found["heartbeat.timeout"] == 0.5
    assert [k for k in found if k.startswith(("heartbeat.request", "tx."))] == []
    assert found["tx_depth"] == 4
    assert found["rx.heartbeat.fields"] == ["axis_error", "axis_state", "procedure_result"]


def test_the_message_pair_picks_the_program(config):
    parameters = BoardNodeParameters(config)
    assert {parameters.program_of(b) for b in (*WHEELS, "wrist", "base")} == {"stm32_board_node"}
    assert parameters.program_of("elbow") == "odrive_axis_node"


def test_a_message_pair_without_a_program_is_refused():
    with pytest.raises(ConfigError, match="has no board node"):
        program("servo", "drill")
