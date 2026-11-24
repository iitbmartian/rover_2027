import pytest
from rclpy.node import Node
from rover_test_utils import unknown_parameters, yaml_parameters
from rover_test_utils.params import flatten

YAML = """
/**:
  ros__parameters:
    use_sim_time: true
mynode:
  ros__parameters:
    gain: 2.0
    limits:
      speed: 1.5
"""


@pytest.mark.unit
def test_flatten_names_nested_parameters_with_dots():
    assert flatten({"a": {"b": 1, "c": {"d": 2}}, "e": 3}) == {"a.b": 1, "a.c.d": 2, "e": 3}


@pytest.mark.unit
def test_yaml_parameters_merges_wildcard_and_node_block(tmp_path):
    f = tmp_path / "p.yaml"
    f.write_text(YAML)
    assert yaml_parameters(f, "mynode") == {"use_sim_time": True, "gain": 2.0, "limits.speed": 1.5}
    assert yaml_parameters(f, "other") == {"use_sim_time": True}


@pytest.mark.ros
def test_a_misspelt_key_is_found(ros):
    node = Node("params_probe")
    node.declare_parameter("gain", 1.0)
    try:
        assert unknown_parameters(node, {"gain": 2.0, "gian": 3.0}) == ["gian"]
        assert unknown_parameters(node, {"gain": 2.0}) == []
    finally:
        node.destroy_node()
