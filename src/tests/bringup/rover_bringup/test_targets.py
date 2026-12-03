"""Mock, simulator and real rover start the same core nodes with the same shared files."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from rover_mobility import estop_latch, wheel_controller_node
from rover_ros_utils import topics

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"
spec = importlib.util.spec_from_file_location("mobility_launch", PATH)
mobility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mobility)

CORE = ["swerve_kinematics", "wheel_controller", "wheel_odometry"]
ESTOP = "estop"


def started(monkeypatch, domain, **arguments):
    """{node name: the keyword arguments its Node action was given}."""
    seen = {}
    monkeypatch.setattr(mobility, "Node", lambda **kw: seen.setdefault(kw["name"], kw))
    context = LaunchContext()
    for name, default, _, _ in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update(domain=domain, publish_odom="true", **arguments)
    mobility.setup(context)
    return seen


def files(node):
    names = [Path(p).name for p in node["parameters"] if isinstance(p, str)]
    return [n for n in names if not n.startswith("mobility_")]  # not the mode's own file


def shared(domain, settings):
    """The shared files of a target's core nodes, the real rover with its directions."""
    directions = ["directions.yaml"] if domain == "real" else []
    return ["rover_limits.yaml", "mobility.yaml", settings, *directions]


@pytest.mark.parametrize("domain", list(mobility.DOMAINS))
def test_every_target_runs_the_same_core_with_the_shared_files(monkeypatch, domain):
    nodes = started(monkeypatch, domain)
    _, adapter, settings, _ = mobility.DOMAINS[domain]
    reading = ["drive_sensor"] if domain == "real" else []
    assert sorted(nodes) == sorted([adapter, *reading, ESTOP, *CORE])
    for name in CORE:
        assert files(nodes[name]) == shared(domain, settings)
        assert nodes[name]["package"] == "rover_mobility"
    assert nodes[adapter]["package"] == mobility.ADAPTERS == "rover_actuators"


@pytest.mark.parametrize("name,value", [("max_speed", 2.0), ("min_turn_radius", 0.5)])
def test_a_file_that_loosens_a_limit_is_refused(monkeypatch, tmp_path, name, value):
    extra = tmp_path / "extra.yaml"
    extra.write_text(f"/**:\n  ros__parameters:\n    {name}: {value}\n")
    with pytest.raises(RuntimeError, match=name):
        started(monkeypatch, "mock", extra_params=str(extra))


def test_a_file_may_lower_a_limit(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("swerve_kinematics:\n  ros__parameters:\n    max_speed: 0.3\n")
    nodes = started(monkeypatch, "mock", extra_params=str(extra))
    assert files(nodes["swerve_kinematics"])[-1] == "slow.yaml"


@pytest.mark.parametrize("domain", list(mobility.DOMAINS))
def test_teleop_takes_the_targets_overrides(monkeypatch, domain):
    settings = mobility.DOMAINS[domain][2]
    nodes = started(monkeypatch, domain, input="joy")
    assert files(nodes["teleop_joy"]) == [
        "rover_limits.yaml",
        "teleop.yaml",
        *shared(domain, settings)[2:],
    ]
    assert nodes["teleop_joy"]["parameters"][-1] == {"use_sim_time": False}


def test_a_targets_top_speed_is_what_full_stick_means(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("/**:\n  ros__parameters:\n    max_speed: 0.3\n")
    nodes = started(monkeypatch, "mock", input="keyboard", extra_params=str(extra))
    # the later file wins, for the teleop that sends and the solver that clips
    for name in ("teleop_rover_gui", "swerve_kinematics"):
        assert files(nodes[name])[-1] == "slow.yaml"
        assert files(nodes[name])[0] == "rover_limits.yaml"


def test_the_names_file_lists_every_name_of_the_code():
    names = Path(get_package_share_directory("rover_bringup")) / "config" / "names.yaml"
    given = yaml.safe_load(names.read_text())["names"]
    code = {v for k, v in vars(topics).items() if k.isupper() and isinstance(v, str)}
    code |= {
        wheel_controller_node.CONTROLLER_CONFIG,
        wheel_controller_node.CONTROLLER_ENABLE,
        estop_latch.ESTOP_REQUEST,
        "joy",
    }
    assert set(given) == code
    assert all(old == new for old, new in given.items()), "the defaults rename nothing"


def test_a_renamed_topic_is_remapped_on_every_node(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_vel: rover/cmd_vel\n")
    nodes = started(monkeypatch, "mock", names=str(names), input="keyboard")
    assert all(n["remappings"] == [("cmd_vel", "rover/cmd_vel")] for n in nodes.values())


def test_an_unknown_name_is_refused(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_val: x\n")
    with pytest.raises(RuntimeError, match="cmd_val"):
        started(monkeypatch, "mock", names=str(names))


def given(node):
    """The parameters of the node's own file, the last one when it is not a shared file."""
    last = node["parameters"][-1]
    if not isinstance(last, str) or not Path(last).name.startswith("mobility_"):
        return {}
    return yaml.safe_load(Path(last).read_text())[node["name"]]["ros__parameters"]


def test_unity_setpoint_mode_lets_unity_run_the_wheel_loops(monkeypatch):
    nodes = started(monkeypatch, "unity")
    assert given(nodes["wheel_controller"]) == {"remote": True}
    assert given(nodes["unity_adapter"]) == {"publish_effort": False}
    assert given(nodes["swerve_kinematics"]) == {}


def test_unity_effort_mode_runs_the_wheel_loops_here(monkeypatch):
    nodes = started(monkeypatch, "unity", unity_control="effort")
    assert given(nodes["wheel_controller"]) == {} and given(nodes["unity_adapter"]) == {}


def test_unity_twist_mode_runs_no_drive_stack(monkeypatch):
    nodes = started(monkeypatch, "unity", unity_control="twist", input="joy")
    assert sorted(nodes) == ["estop", "joy_node", "teleop_joy", "unity_adapter"]
    assert given(nodes["unity_adapter"]) == {"publish_effort": False}


def test_unity_control_is_ignored_by_the_other_targets(monkeypatch):
    nodes = started(monkeypatch, "mock", unity_control="twist")
    assert sorted(nodes) == sorted(["mock_adapter", ESTOP, *CORE])


@pytest.mark.parametrize("domain", list(mobility.DOMAINS))
def test_every_target_starts_the_estop_owner_without_a_teleop(monkeypatch, domain):
    nodes = started(monkeypatch, domain, input="none")
    assert nodes["estop"]["package"] == "rover_mobility"
    assert nodes["estop"]["executable"] == "estop"
    assert nodes["estop"]["parameters"][-1] == {"use_sim_time": False}
    assert files(nodes["estop"])[:2] == ["rover_limits.yaml", "mobility.yaml"]


def test_the_real_adapter_is_two_nodes_each_with_its_packages_file(monkeypatch, tmp_path):
    extra = tmp_path / "extra.yaml"
    extra.write_text("drive_sensor:\n  ros__parameters:\n    source_timeout: 0.2\n")
    nodes = started(monkeypatch, "real", extra_params=str(extra))
    for name, package in (("drive_actuator", "rover_actuators"), ("drive_sensor", "rover_sensors")):
        assert nodes[name]["package"] == package
        wanted = ["can_topics.yaml", "rover_limits.yaml", "mobility.yaml", "real_drive.yaml"]
        assert files(nodes[name]) == [*wanted, "directions.yaml", "extra.yaml"]
        for file in ("real_drive.yaml", "directions.yaml"):
            own = [p for p in nodes[name]["parameters"] if str(p).endswith(file)]
            assert own == [mobility.share(package, "config", file)]
