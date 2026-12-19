"""Reading the parameters of running nodes and checking them, with a fake node."""

from types import SimpleNamespace

import pytest
import yaml
from localisation_testing import running
from rcl_interfaces.msg import ParameterType, ParameterValue

pytestmark = pytest.mark.unit


class Client:
    def __init__(self, ready, values, answers):
        self.ready, self.values, self.answers, self.asked = ready, values, answers, None

    def wait_for_service(self, timeout_sec):
        return self.ready

    def call_async(self, request):
        self.asked = list(request.names)
        pending = iter([False] if self.answers else [])
        return SimpleNamespace(
            done=lambda: next(pending, self.answers),
            result=lambda: SimpleNamespace(values=self.values),
        )


class Node:
    def __init__(self, client):
        self.client, self.services, self.destroyed = client, [], []

    def create_client(self, _type, service):
        self.services.append(service)
        return self.client

    def destroy_client(self, client):
        self.destroyed.append(client)


def test_values_come_back_as_plain_python(monkeypatch):
    monkeypatch.setattr(running.rclpy, "spin_once", lambda *_, **__: None)
    values = [
        ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[1.0, 2.5]),
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
        ParameterValue(),
    ]
    client = Client(True, values, answers=True)
    node = Node(client)
    found = running.read(node, {"ekf_node": {"q": 0, "two_d": 0, "unset": 0}})
    assert found == {"ekf_node": {"q": [1.0, 2.5], "two_d": True, "unset": None}}
    assert node.services == ["/ekf_node/get_parameters"]
    assert client.asked == ["q", "two_d", "unset"]
    assert node.destroyed == [client]


def test_a_node_that_is_not_there_is_named():
    node = Node(Client(False, [], answers=False))
    with pytest.raises(RuntimeError, match="no running node ukf_node"):
        running.read(node, {"ukf_node": {"q": 0}})


def test_a_node_that_never_answers_is_named(monkeypatch):
    monkeypatch.setattr(running, "TIMEOUT", -1.0)
    node = Node(Client(True, [], answers=False))
    with pytest.raises(RuntimeError, match="aekf did not answer"):
        running.read(node, {"aekf": {"q": 0}})


@pytest.fixture
def checked(monkeypatch):
    def with_problems(problems):
        monkeypatch.setattr(running.forwarding, "expected", lambda *_: {"ekf": {"rate": 50}})
        monkeypatch.setattr(running, "read", lambda *_: {"ekf": {"rate": 30}})
        monkeypatch.setattr(running.forwarding, "mismatches", lambda *_: problems)
        monkeypatch.setattr(running.forwarding, "count", lambda _: 1)

    return with_problems


def test_what_the_nodes_run_with_is_recorded(checked, tmp_path):
    checked([])
    record = tmp_path / "parameters.yaml"
    assert running.check(None, "base", ["ekf"], None, record) == 1
    assert yaml.safe_load(record.read_text()) == {"ekf": {"rate": 30}}


def test_a_parameter_that_is_not_as_chosen_stops_the_run(checked, tmp_path):
    checked(["ekf rate is 30, chosen 50"])
    with pytest.raises(RuntimeError, match="1 parameters are not as chosen:\nekf rate is 30"):
        running.check(None, "base", ["ekf"], None, tmp_path / "parameters.yaml")
