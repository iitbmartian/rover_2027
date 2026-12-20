import node_member_check
import pytest
from tree import write

pytestmark = pytest.mark.unit


def found(tmp_path, *sources):
    files = {f"src/g/p/mod{i}.py": text for i, text in enumerate(sources)}
    return node_member_check.problems(write(tmp_path, files))


NODE = (
    "from rclpy.node import Node\n\n"
    "class N(Node):\n"
    "    def __init__(self):\n"
    "        super().__init__('n')\n"
)


@pytest.mark.parametrize(
    "name",
    ["context", "executor", "handle", "_clients", "_services", "_timers", "clock", "namespace"],
)
def test_a_node_that_assigns_a_member_of_node_is_found(tmp_path, name):
    assert f"assigns self.{name}" in "\n".join(found(tmp_path, NODE + f"        self.{name} = 1\n"))


def test_a_property_named_like_a_member_of_node_is_found(tmp_path):
    body = "    @property\n    def context(self):\n        return 'arm'\n"
    assert "defines context" in "\n".join(found(tmp_path, NODE + body))


def test_a_class_attribute_named_like_a_member_of_node_is_found(tmp_path):
    assert "sets executor" in "\n".join(found(tmp_path, NODE + "    executor = None\n"))


def test_a_method_of_node_assigned_on_self_is_found(tmp_path):
    assert "get_logger" in "\n".join(found(tmp_path, NODE + "        self.get_logger = print\n"))


def test_a_tuple_and_an_augmented_assignment_are_found(tmp_path):
    body = "        self.a, self.timers = 1, 2\n        self._guards += [1]\n"
    errors = found(tmp_path, NODE + body)
    assert len(errors) == 2


def test_a_subclass_of_a_node_class_in_another_file_is_found(tmp_path):
    child = "from mod0 import N\n\nclass Child(N):\n    def go(self):\n        self.context = 1\n"
    assert "Child assigns self.context" in "\n".join(found(tmp_path, NODE, child))


def test_destroy_node_may_be_overridden(tmp_path):
    body = "    def destroy_node(self):\n        super().destroy_node()\n"
    assert found(tmp_path, NODE + body) == []


def test_names_of_their_own_pass(tmp_path):
    body = (
        "        self.contexts = []\n"
        "        self.active_context = 'drive'\n"
        "        self._service_clients = {}\n"
    )
    assert found(tmp_path, NODE + body) == []


def test_a_class_that_is_no_node_may_use_any_name(tmp_path):
    plain = (
        "class Holder:\n"
        "    def __init__(self):\n"
        "        self.context = 1\n"
        "        self._clients = []\n"
    )
    assert found(tmp_path, plain) == []


def test_the_sources_of_the_repository_hold_no_clash():
    assert node_member_check.problems(node_member_check.REPO) == []


def test_the_rule_reads_the_nodes_of_the_repository():
    classes = node_member_check.node_classes(node_member_check.parse(node_member_check.REPO))
    names = {c.name for _, c in classes}
    assert {"Probe", "OperatorNode", "KeyboardNode", "WheelControllerNode"} <= names


@pytest.mark.parametrize(
    "line",
    [
        "self.__dict__.setdefault('_clients', {})",
        "setattr(self, 'context', 'arm')",
    ],
)
def test_a_member_set_by_name_is_found(tmp_path, line):
    assert found(tmp_path, NODE + f"        {line}\n") != []
