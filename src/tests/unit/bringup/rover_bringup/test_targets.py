"""Mock, simulator and real rover start the same core nodes with the same shared files."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from rover_drive_control import wheel_controller_node
from rover_node_kit.node import topic_names as topics
from rover_safety.estop import estop_node

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"
spec = importlib.util.spec_from_file_location("mobility_launch", PATH)
mobility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mobility)

CORE = ["swerve_kinematics", "wheel_controller", "wheel_odometry"]
ESTOP = "estop"


def started(monkeypatch, domain, **arguments):
    """{node name, or the executable of a process without one: the arguments of its Node action}."""
    seen = {}
    monkeypatch.setattr(
        mobility, "Node", lambda **kw: seen.setdefault(kw.get("name", kw["executable"]), kw)
    )
    context = LaunchContext()
    for name, default, _, _ in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update({"publish_odom": "true", **arguments}, domain=domain)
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
    adapter = "drive_adapter" if domain == "real" else adapter  # one process, two nodes
    assert sorted(nodes) == sorted([adapter, ESTOP, *CORE])
    for name in CORE:
        assert files(nodes[name]) == shared(domain, settings)
        assert nodes[name]["package"] == "rover_drive_control"
    assert nodes[adapter]["package"] == mobility.ADAPTERS == "rover_actuators"


@pytest.mark.parametrize("name,value", [("max_speed", 2.0), ("min_turn_radius", 0.5)])
def test_a_file_that_loosens_a_limit_is_refused(monkeypatch, tmp_path, name, value):
    extra = tmp_path / "extra.yaml"
    extra.write_text(f"/**:\n  ros__parameters:\n    {name}: {value}\n")
    with pytest.raises(RuntimeError, match=name):
        started(monkeypatch, "mock", extra_params=str(extra))


@pytest.mark.parametrize("domain", list(mobility.DOMAINS))
def test_wheel_odometry_starts_by_itself_on_the_mock_only(monkeypatch, domain):
    nodes = started(monkeypatch, domain, publish_odom="auto")
    assert ("wheel_odometry" in nodes) == (domain == "mock")


def test_wheel_odometry_publishes_tf_in_the_mock_file_only():
    share = Path(get_package_share_directory("rover_actuators")) / "config"
    shared_file = (
        Path(get_package_share_directory("rover_drive_control")) / "config" / "mobility.yaml"
    )
    assert (
        yaml.safe_load(shared_file.read_text())["wheel_odometry"]["ros__parameters"]["publish_tf"]
        is False
    )
    owners = [
        settings
        for _, _, settings, _ in mobility.DOMAINS.values()
        if "wheel_odometry" in yaml.safe_load((share / settings).read_text())
    ]
    assert owners == ["mock.yaml"]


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
        "names.yaml",
        "drive.yaml",
        "xbox.yaml",
        "keyboard.yaml",
        "joy.yaml",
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
        estop_node.ESTOP_REQUEST,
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
    assert nodes["estop"]["package"] == "rover_safety"
    assert nodes["estop"]["executable"] == "estop"
    assert nodes["estop"]["parameters"][-1] == {"use_sim_time": False}
    assert files(nodes["estop"])[:2] == ["rover_limits.yaml", "estop.yaml"]


def test_the_real_adapter_is_one_process_with_the_files_of_both_packages(monkeypatch, tmp_path):
    extra = tmp_path / "extra.yaml"
    extra.write_text("drive_sensor:\n  ros__parameters:\n    source_timeout: 0.2\n")
    node = started(monkeypatch, "real", extra_params=str(extra))["drive_adapter"]
    assert node["package"] == "rover_actuators" and "name" not in node  # it would rename both
    both = ["real_drive.yaml", "real_drive.yaml", "directions.yaml", "directions.yaml"]
    wanted = ["can_topics.yaml", "rover_limits.yaml", "mobility.yaml", *both, "extra.yaml"]
    assert files(node) == wanted
    for file in ("real_drive.yaml", "directions.yaml"):
        own = [p for p in node["parameters"] if str(p).endswith(file)]
        assert own == [
            mobility.share(p, "config", file) for p in ("rover_actuators", "rover_sensors")
        ]
