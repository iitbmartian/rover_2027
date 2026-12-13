import pytest
from example_interfaces.action import Fibonacci
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_test_utils import Probe, contract_problems, load_contract
from rover_test_utils.graph import parse_qos
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

CONTRACT = {
    "publishes": [{"topic": "chatter", "type": "std_msgs/msg/String"}],
    "subscribes": [{"topic": "cmd", "type": "std_msgs/msg/Float64"}],
}


class Demo(Node):
    def __init__(self, qos=10, extra_topic=None):
        super().__init__("demo")
        self.create_publisher(String, "chatter", qos)
        self.create_subscription(Float64, "cmd", lambda m: None, 10)
        if extra_topic:
            self.create_publisher(String, extra_topic, 10)


@pytest.mark.unit
def test_parse_qos():
    got = parse_qos("reliable, transient local, depth 1")
    assert got == {
        "reliability": ReliabilityPolicy.RELIABLE,
        "durability": DurabilityPolicy.TRANSIENT_LOCAL,
        "depth": 1,
    }
    with pytest.raises(ValueError):
        parse_qos("reliable, sparkly")


@pytest.mark.unit
def test_parse_qos_knows_the_sensor_data_profile_the_teleop_contract_names():
    assert parse_qos("sensor data") == {
        "reliability": ReliabilityPolicy.BEST_EFFORT,
        "durability": DurabilityPolicy.VOLATILE,
        "depth": 5,
    }


@pytest.fixture
def watcher(ros):
    p = Probe("watcher")
    with ros.running(p):
        yield p


@pytest.mark.ros
def test_a_matching_contract_has_no_problems(ros, watcher):
    with ros.running(Demo()):
        assert contract_problems(watcher, CONTRACT, ["demo"], timeout=5) == []


@pytest.mark.ros
def test_a_wrong_type_is_reported(ros, watcher):
    bad = {**CONTRACT, "publishes": [{"topic": "chatter", "type": "std_msgs/msg/Float64"}]}
    with ros.running(Demo()):
        problems = contract_problems(watcher, bad, ["demo"], timeout=1)
    assert any("chatter" in p and "type" in p for p in problems)


@pytest.mark.ros
def test_a_missing_topic_is_reported(ros, watcher):
    extra = {
        **CONTRACT,
        "publishes": CONTRACT["publishes"] + [{"topic": "ghost", "type": "std_msgs/msg/String"}],
    }
    with ros.running(Demo()):
        problems = contract_problems(watcher, extra, ["demo"], timeout=1)
    assert any("ghost" in p for p in problems)


@pytest.mark.ros
def test_an_undeclared_topic_is_reported(ros, watcher):
    with ros.running(Demo(extra_topic="secret")):
        problems = contract_problems(watcher, CONTRACT, ["demo"], timeout=1)
    assert any("secret" in p and "not in the contract" in p for p in problems)


@pytest.mark.ros
def test_a_qos_mismatch_is_reported(ros, watcher):
    wanted = {
        **CONTRACT,
        "publishes": [
            {
                "topic": "chatter",
                "type": "std_msgs/msg/String",
                "qos": "reliable, transient local, depth 1",
            }
        ],
    }
    volatile = QoSProfile(depth=10, durability=DurabilityPolicy.VOLATILE)
    with ros.running(Demo(qos=volatile)):
        problems = contract_problems(watcher, wanted, ["demo"], timeout=1)
    assert any("durability" in p for p in problems)


def test_an_endpoint_whose_node_name_is_not_known_yet_counts_for_the_nodes_under_test():
    from types import SimpleNamespace

    from rover_test_utils.graph import UNKNOWN_NODE, _endpoints

    info = SimpleNamespace(node_name=UNKNOWN_NODE)
    other = SimpleNamespace(node_name="stranger")
    node = SimpleNamespace(get_subscriptions_info_by_topic=lambda topic: [info, other])
    assert _endpoints(node, "/joy", "subscribes", ["teleop_joy"], count_unknown=True) == [info]
    # but it never makes a topic look declared-or-not by itself
    assert _endpoints(node, "/joy", "subscribes", ["teleop_joy"]) == []


@pytest.mark.ros
def test_an_entry_that_needs_an_option_is_left_out(ros, watcher):
    optional = {
        **CONTRACT,
        "publishes": CONTRACT["publishes"]
        + [{"topic": "ghost", "type": "std_msgs/msg/String", "only": "remote: true"}],
    }
    with ros.running(Demo()):
        assert contract_problems(watcher, optional, ["demo"], timeout=2) == []


@pytest.mark.ros
def test_a_missing_service_and_a_wrong_action_type_are_reported(ros, watcher):
    node = Demo()
    node.create_service(Trigger, "reset", lambda request, response: response)
    server = ActionServer(node, Fibonacci, "count", lambda goal: Fibonacci.Result())
    wanted = {
        **CONTRACT,
        "services": [
            {"name": "reset", "type": "std_srvs/srv/Trigger"},
            {"name": "ghost", "type": "std_srvs/srv/Trigger"},
        ],
        "actions": [{"name": "count", "type": "example_interfaces/action/Other"}],
    }
    with ros.running(node):
        problems = contract_problems(watcher, wanted, ["demo"], timeout=2)
        server.destroy()
    assert len(problems) == 2
    assert any("/ghost" in p and "no node serves it" in p for p in problems)
    assert any("/count" in p and "type" in p for p in problems)


def test_an_option_that_is_on_makes_its_entries_count(tmp_path):
    path = tmp_path / "contract.yaml"
    path.write_text('publishes:\n  - {topic: a, type: t, only: "x: true"}\n')
    assert load_contract(path)["publishes"][0]["only"] == "x: true"
    assert "only" not in load_contract(path, on=("x: true",))["publishes"][0]


@pytest.mark.ros
def test_a_pattern_entry_is_met_by_a_live_topic_that_matches(ros, watcher):
    wanted = {**CONTRACT, "publishes": [{"topic": "chat*", "type": "std_msgs/msg/String"}]}
    with ros.running(Demo()):
        assert contract_problems(watcher, wanted, ["demo"], timeout=5) == []


@pytest.mark.ros
def test_a_pattern_with_the_wrong_type_names_the_live_topics_it_matched(ros, watcher):
    wanted = {**CONTRACT, "publishes": [{"topic": "chat*", "type": "std_msgs/msg/Float64"}]}
    with ros.running(Demo()):
        problems = contract_problems(watcher, wanted, ["demo"], timeout=1)
    assert any("chat*" in p and "/chatter" in p and "type" in p for p in problems)


@pytest.mark.ros
def test_a_pattern_that_matches_no_live_topic_is_reported(ros, watcher):
    wanted = {**CONTRACT, "publishes": [{"topic": "ghost*", "type": "std_msgs/msg/String"}]}
    with ros.running(Demo()):
        problems = contract_problems(watcher, wanted, ["demo"], timeout=1)
    assert any("ghost*" in p and "nothing does" in p for p in problems)


@pytest.mark.ros
def test_a_live_topic_counts_as_listed_when_a_pattern_matches_it(ros, watcher):
    with ros.running(Demo(extra_topic="chat_extra")):
        wanted = {**CONTRACT, "publishes": [{"topic": "chat*", "type": "std_msgs/msg/String"}]}
        assert contract_problems(watcher, wanted, ["demo"], timeout=5) == []


@pytest.mark.unit
def test_an_entry_can_name_several_groups_or_all_of_them(tmp_path):
    path = tmp_path / "contract.yaml"
    path.write_text(
        "publishes:\n  - {topic: a, type: t, by: [x, y]}\n  - {topic: b, type: t, by: '*'}\n"
        "  - {topic: c, type: t, by: z}\n  - {topic: d, type: t}\n"
    )
    names = {e["topic"] for e in load_contract(path, by="y")["publishes"]}
    assert names == {"a", "b"}
    assert {e["topic"] for e in load_contract(path)["publishes"]} == {"d"}
