"""can.launch.py: the nodes its arguments select, and the values it sets for them."""

import importlib.util
import sys
from pathlib import Path

import pytest
import yaml

pytest.importorskip("launch_ros")
from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # noqa: E402

REPO = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))
from rover_configs import ConfigLoader, LaunchFiles  # noqa: E402
from rover_configs.write_parameters import ParameterWriter  # noqa: E402

pytestmark = pytest.mark.unit

PACKAGE = REPO / "src" / "hardware" / "can" / "rover_can_bus"
LAUNCH = PACKAGE / "launch" / "can.launch.py"


@pytest.fixture
def launch(tmp_path, monkeypatch):
    """The launch module reading the files of this checkout. Its Node, ComposableNode and container
    actions are recorded in `launch.seen`, not run."""
    config = ConfigLoader(REPO / "configs").load()
    ParameterWriter(config).write(tmp_path / "ros")

    class Files(LaunchFiles):
        def __init__(self):
            super().__init__(config, tmp_path / "ros")

    spec = importlib.util.spec_from_file_location("can_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.seen, module.loads = {}, []
    monkeypatch.setattr(module, "LaunchFiles", Files)
    for action in ("Node", "ComposableNode", "ComposableNodeContainer"):
        monkeypatch.setattr(module, action, lambda **kw: module.seen.setdefault(kw["name"], kw))
    monkeypatch.setattr(module, "LoadComposableNodes", lambda **kw: module.loads.append(kw))
    return module


@pytest.fixture
def started(launch):
    """start(**arguments) -> {node name: the arguments of its action}."""

    def start(**given):
        given.setdefault("respawn", "false")  # a respawn handler needs a real process action
        launch.seen.clear()
        entities = launch.generate_launch_description().entities
        context = LaunchContext()
        for entity in entities:
            if isinstance(entity, DeclareLaunchArgument):
                entity.execute(context)
        context.launch_configurations.update(given)
        for entity in entities:
            if isinstance(entity, OpaqueFunction):
                entity.execute(context)
        return dict(launch.seen)

    return start


def setting(node, key):
    """The value `key` the node ends up with: the last of its parameter files that sets it."""
    for entry in reversed(node["parameters"]):
        tree = yaml.safe_load(Path(entry).read_text())
        block = (tree.get(node["name"]) or {}).get("ros__parameters", {})
        if key in block:
            return block[key]
    return None


def test_it_declares_every_argument_of_the_one_can_launch(launch):
    declared = {
        e.name
        for e in launch.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert declared == {
        "buses",
        "channel",
        "boards",
        "composed",
        "respawn",
        "manager",
        "supervisor",
        "topics",
        "can_params",
        "manager_params",
        "supervisor_params",
    }


def test_by_default_every_bus_gets_a_driver_a_manager_and_one_supervisor(started):
    nodes = started()
    assert sorted(nodes) == [
        "can_bus_can0",
        "can_bus_can1",
        "can_container",
        "can_manager_can0",
        "can_manager_can1",
        "can_supervisor",
    ]
    assert nodes["can_container"]["package"] == "rclcpp_components"
    assert nodes["can_supervisor"]["executable"] == "can_supervisor"


def test_each_driver_is_loaded_by_itself_so_a_lost_answer_stops_no_other(started, launch):
    started()
    assert [load["target_container"] for load in launch.loads] == ["can_container"] * 2
    loaded = [[n["name"] for n in x["composable_node_descriptions"]] for x in launch.loads]
    assert loaded == [["can_bus_can0"], ["can_bus_can1"]]


def test_the_drivers_wait_for_the_supervisor_to_activate_them(started):
    nodes = started()
    assert setting(nodes["can_bus_can0"], "autostart") is False
    assert setting(nodes["can_bus_can1"], "autostart") is False


def test_without_the_supervisor_the_drivers_keep_their_autostart(started):
    nodes = started(supervisor="false")
    assert "can_supervisor" not in nodes
    assert setting(nodes["can_bus_can0"], "autostart") is True  # the driver file's own


def test_one_bus_by_name_with_its_interface(started):
    nodes = started(buses="can1", channel="vcan0", composed="false")
    assert sorted(nodes) == ["can_bus_can1", "can_manager_can1", "can_supervisor"]
    assert setting(nodes["can_bus_can1"], "channel") == "vcan0"
    assert setting(nodes["can_manager_can1"], "channel") == "vcan0"
    assert setting(nodes["can_supervisor"], "buses") == "can1"


def test_the_supervisor_gets_the_files_and_whether_a_manager_runs(started):
    nodes = started(manager="false")
    assert "can_manager_can0" not in nodes
    supervisor = nodes["can_supervisor"]
    assert setting(supervisor, "manager_expected") is False
    assert setting(supervisor, "buses") == "can0,can1"
    assert setting(supervisor, "irq_priority") == yaml_driver()["irq_priority"]
    assert [Path(p).name for p in supervisor["parameters"][:3]] == [
        "names.yaml",
        "supervisor.yaml",
        "can_supervisor.yaml",  # the buses, boards and layouts rover_configs wrote
    ]


def yaml_driver():
    path = REPO / "configs" / "can" / "driver.yaml"
    return yaml.safe_load(path.read_text())["can_bus"]["ros__parameters"]


def test_the_supervisor_gets_the_hash_of_each_board_that_reports_one(started):
    from rover_configs.config_hash import ConfigHashes

    hashes = setting(started()["can_supervisor"], "board_hash")
    assert hashes == ConfigHashes.installed().all()
    assert sorted(hashes) == sorted(["fr", "fl", "br", "bl", "wrist", "base", "gripper"])
    assert len(set(hashes.values())) == len(hashes)


def test_boards_set_the_boards_that_run_and_leave_out_a_bus_without_them(started):
    nodes = started(boards="fr,fl", channel="can0=vcan0")
    assert "can_bus_can1" not in nodes
    assert setting(nodes["can_bus_can0"], "start_boards") == ["fr", "fl"]
    assert setting(nodes["can_bus_can0"], "channel") == "vcan0"


def test_one_channel_for_two_buses_is_refused(started):
    with pytest.raises(ValueError, match="can0=vcan0,can1=vcan0"):
        started(channel="vcan0")


def test_a_flag_that_is_no_boolean_is_refused(started):
    with pytest.raises(RuntimeError, match="respawn must be true or false"):
        started(respawn="yes")


def test_a_file_with_an_old_node_block_stops_the_launch(started, tmp_path):
    old = tmp_path / "old.yaml"
    old.write_text("wheel:\n  ros__parameters: {brake_hold: false}\n")
    with pytest.raises(RuntimeError, match="wheel_boards"):
        started(can_params=str(old))
