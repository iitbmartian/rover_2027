"""BoardLayers: defaults, class and board of configs/can/boards.yaml merge key by key, and a key
no layer defines is refused. The shipped file loads into the same RoverConfig as before."""

import copy
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import BoardLayers, ConfigError, ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

SMALL = {
    "defaults": {
        "topics": {"state": "hw/{board}/state", "tx": "can/{board}/tx"},
        "node": {"tx_depth": 1, "restart_delay": 0.5},
    },
    "classes": {
        "odrive": {
            "messages": "odrive",
            "node": {"tx_depth": 4},
            "heartbeat": {"reply": "heartbeat", "timeout": 0.5},
            "frames": {
                "heartbeat": {
                    "direction": "rx",
                    "type": 1,
                    "length": 6,
                    "fields": {"axis_state": {"offset": 4, "type": "uint8", "unit": "state"}},
                }
            },
        }
    },
    "boards": {
        "elbow": {"class": "odrive", "node_id": 7, "bus": "can1"},
        "shoulder": {
            "class": "odrive",
            "node_id": 6,
            "bus": "can1",
            "node": {"restart_delay": 2.0},
        },
    },
}


@pytest.fixture
def content():
    return copy.deepcopy(SMALL)


def test_a_later_layer_wins_key_by_key(content):
    layers = BoardLayers(content)
    assert layers.board("elbow")["node"] == {"tx_depth": 4, "restart_delay": 0.5}
    assert layers.board("shoulder")["node"] == {"tx_depth": 4, "restart_delay": 2.0}


def test_a_list_replaces_where_a_map_merges(content):
    content["classes"]["odrive"]["frames"]["heartbeat"]["safe"] = [0, 0, 0]
    content["boards"]["elbow"]["frames"] = {"heartbeat": {"safe": [1]}}
    layers = BoardLayers(content)
    assert layers.board("elbow")["frames"]["heartbeat"]["safe"] == [1]
    assert layers.board("elbow")["frames"]["heartbeat"]["length"] == 6
    assert layers.board("shoulder")["frames"]["heartbeat"]["safe"] == [0, 0, 0]


def test_the_board_and_its_bus_fill_the_topic_patterns(content):
    topics = BoardLayers(content).board("elbow")["topics"]
    assert (topics["state"], topics["tx"]) == ("hw/elbow/state", "can/elbow/tx")


def test_the_layers_list_their_names_in_file_order(content):
    layers = BoardLayers(content)
    assert layers.boards == ("elbow", "shoulder") and layers.classes == ("odrive",)
    assert layers.class_of("shoulder") == "odrive"


@pytest.mark.parametrize(
    "where,key",
    [
        (("defaults",), "colour"),
        (("defaults", "node"), "speed"),
        (("classes", "odrive"), "gear_ratio"),
        (("classes", "odrive", "frames", "heartbeat"), "scalee"),
        (("classes", "odrive", "frames", "heartbeat", "fields", "axis_state"), "unitt"),
        (("boards", "elbow"), "gear_ratio"),
    ],
)
def test_an_unknown_key_is_refused_with_its_path(content, where, key):
    layer = content
    for part in where:
        layer = layer[part]
    layer[key] = 1
    with pytest.raises(ConfigError, match=rf"boards\.yaml: .*{key} is an unknown key"):
        BoardLayers(content)


def test_a_board_may_not_add_what_its_class_lacks(content):
    content["boards"]["elbow"]["node"] = {"state_depth": 3}
    with pytest.raises(ConfigError, match=r"boards\.elbow\.node\.state_depth is defined by no"):
        BoardLayers(content)


def test_a_board_needs_a_class_a_node_id_and_a_bus(content):
    del content["boards"]["elbow"]["bus"]
    with pytest.raises(ConfigError, match=r"boards\.elbow\.bus is missing"):
        BoardLayers(content)
    content["boards"]["elbow"].update(bus="can1", **{"class": "drill"})
    with pytest.raises(ConfigError, match="class drill is not in classes"):
        BoardLayers(content)


def test_a_layer_that_is_missing_is_refused(content):
    del content["classes"]
    with pytest.raises(ConfigError, match="classes is missing"):
        BoardLayers(content)


def test_the_shipped_file_has_no_unknown_key():
    content = yaml.safe_load((CONFIGS / "can" / "boards.yaml").read_text(encoding="utf-8"))
    layers = BoardLayers(content)
    assert layers.classes == ("odrive", "stm32", "stm32_servo")
    assert layers.boards == (
        "fr",
        "fl",
        "br",
        "bl",
        "wrist",
        "shoulder",
        "elbow",
        "base",
        "gripper",
    )
    assert layers.board("fr")["topics"]["command"] == "hw/fr/command"
    assert layers.board("elbow")["node"]["tx_depth"] == 4


def test_the_gripper_has_one_motor_and_the_servo_in_the_shipped_file():
    frames = BoardLayers(
        yaml.safe_load((CONFIGS / "can" / "boards.yaml").read_text(encoding="utf-8"))
    ).board("gripper")["frames"]
    assert "motor2_sensors" not in frames and "motor1_sensors" in frames
    assert tuple(frames["motors"]["fields"]) == ("motor1.duty", "sequence", "servo")
    assert frames["motors"]["length"] == 6


def test_the_loader_gives_each_board_its_merged_spec():
    config = ConfigLoader(CONFIGS).load()
    spec = {s.name: s for s in config.specs}
    assert [s.name for s in config.specs] == [n.name for n in config.nodes]
    assert (spec["fr"].class_name, spec["fr"].messages) == ("stm32", "stm32")
    assert spec["shoulder"].messages == "odrive"
    assert spec["fl"].layers["frames"]["motors"]["fields"]["motor2.duty"]["full"] == 1000


def test_every_board_has_the_tx_depth_of_its_layers():
    config = ConfigLoader(CONFIGS).load()
    layers = BoardLayers(
        yaml.safe_load((CONFIGS / "can" / "boards.yaml").read_text(encoding="utf-8"))
    )
    assert {n.name: n.tx_depth for n in config.nodes} == {
        n.name: layers.board(n.name)["node"]["tx_depth"] for n in config.nodes
    }


def test_a_class_removes_a_frame_and_a_field_of_its_base_with_null(content):
    content["classes"]["odrive"]["frames"]["status"] = {"direction": "rx", "type": 2, "length": 1}
    content["classes"]["odrive"]["frames"]["heartbeat"]["fields"]["spare"] = {
        "offset": 5,
        "type": "uint8",
        "unit": "state",
    }
    content["classes"]["small"] = {
        "extends": "odrive",
        "frames": {"status": None, "heartbeat": {"fields": {"spare": None}}},
    }
    content["boards"]["gripper"] = {"class": "small", "node_id": 10, "bus": "can1"}
    layers = BoardLayers(content)
    frames = layers.board("gripper")["frames"]
    assert tuple(frames) == ("heartbeat",)
    assert tuple(frames["heartbeat"]["fields"]) == ("axis_state",)
    assert "status" in layers.board("elbow")["frames"]  # the base class keeps it


@pytest.mark.parametrize(
    "over",
    [{"frames": {"nothing": None}}, {"frames": {"heartbeat": {"fields": {"nothing": None}}}}],
)
def test_null_for_a_name_the_base_lacks_is_refused(content, over):
    content["classes"]["small"] = {"extends": "odrive", **over}
    content["boards"]["gripper"] = {"class": "small", "node_id": 10, "bus": "can1"}
    with pytest.raises(ConfigError, match=r"nothing is null, but no earlier layer has it"):
        BoardLayers(content)
