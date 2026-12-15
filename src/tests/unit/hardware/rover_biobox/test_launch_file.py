"""biobox.launch.py starts the chosen biobox nodes with their own file and names."""

import importlib.util
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from rover_biobox.settings import NODES

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_biobox")) / "launch" / "biobox.launch.py"


def started(monkeypatch, **given):
    spec = importlib.util.spec_from_file_location("biobox_launch", PATH)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    seen = []
    monkeypatch.setattr(launch, "Node", lambda **kw: seen.append(kw) or kw)
    context = LaunchContext()
    description = launch.generate_launch_description()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations.update(given)
    for entity in description.entities:
        if isinstance(entity, OpaqueFunction):
            entity.execute(context)
    return seen


def test_it_starts_all_six_nodes_by_default(monkeypatch):
    nodes = started(monkeypatch)
    assert [n["name"] for n in nodes] == list(NODES)
    assert all(n["executable"] == n["name"] for n in nodes)


def test_each_node_loads_its_own_file_first(monkeypatch):
    for node in started(monkeypatch):
        assert Path(node["parameters"][0]).name == f"{node['name']}.yaml"
        assert node["parameters"][-1] == {"use_sim_time": False}


def test_names_come_from_names_yaml(monkeypatch):
    by_name = {n["name"]: dict(n["remappings"]) for n in started(monkeypatch)}
    assert by_name["biobox_driver"]["feed"] == "feed"
    assert by_name["assay_model"]["estimate"] == "biobox/estimate_concentration"


def test_a_chosen_subset_starts_alone(monkeypatch):
    nodes = started(monkeypatch, nodes="biobox_driver, box_supervisor")
    assert [n["name"] for n in nodes] == ["biobox_driver", "box_supervisor"]


def test_an_unknown_node_stops_the_launch(monkeypatch):
    with pytest.raises(RuntimeError, match="not a biobox node: wheel"):
        started(monkeypatch, nodes="wheel")
