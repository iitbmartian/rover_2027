"""joints.launch.py starts the model and the joints of one domain, and refuses a lockstep that is
not Unity's. Read from what it includes; nothing runs."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "joints.launch.py"
spec = importlib.util.spec_from_file_location("joints_launch", PATH)
joints = importlib.util.module_from_spec(spec)
spec.loader.exec_module(joints)

MODEL = "rover_description/description.launch.py"
JOINTS = {
    "hardware": "rover_joints/joints.launch.py",
    "gazebo": "rover_gazebo/adapter.launch.py",
    "unity": "rover_unity/adapter.launch.py",
}


class Started:
    """What one start included: package/launch file -> its launch arguments, in order."""

    def __init__(self):
        self.includes = {}

    def late(self, launch_file):
        """The parameters the file written for an include holds, {} for none."""
        path = self.includes[launch_file]["late_params"]
        return yaml.safe_load(Path(path).read_text()) if path else {}


def started(monkeypatch, domain, **arguments):
    """The Started of a domain with the default arguments, and what is given."""
    seen = Started()

    def include(package, launch_file, **given):
        seen.includes[f"{package}/{launch_file}"] = {k: str(v) for k, v in given.items()}
        return (package, launch_file)

    monkeypatch.setattr(joints, "include", include)
    context = LaunchContext()
    context.launch_configurations["domain"] = domain
    for declared in joints.JointsLaunch().description().entities:
        if isinstance(declared, DeclareLaunchArgument):
            declared.execute(context)
    context.launch_configurations.update(arguments)
    actions = joints.JointsLaunch().setup(context)
    assert actions == [tuple(MODEL.split("/")), tuple(JOINTS[domain].split("/"))]
    return seen


@pytest.mark.parametrize("domain", list(JOINTS))
def test_each_domain_starts_the_model_then_its_own_joints(monkeypatch, domain):
    seen = started(monkeypatch, domain)
    assert list(seen.includes) == [MODEL, JOINTS[domain]]


def test_the_domain_is_required_and_has_the_three_choices():
    declared = {
        a.name: a
        for a in joints.JointsLaunch().description().entities
        if isinstance(a, DeclareLaunchArgument)
    }
    assert declared["domain"].default_value is None
    assert list(declared["domain"].choices) == ["hardware", "gazebo", "unity"]


@pytest.mark.parametrize(
    ("domain", "clock"), [("hardware", "false"), ("gazebo", "true"), ("unity", "false")]
)
def test_the_clock_of_the_model_and_the_joints_follows_the_domain(monkeypatch, domain, clock):
    seen = started(monkeypatch, domain)
    assert {given["use_sim_time"] for given in seen.includes.values()} == {clock}


@pytest.mark.parametrize("domain", list(JOINTS))
def test_use_sim_time_overrides_the_domain(monkeypatch, domain):
    on = started(monkeypatch, domain, use_sim_time="true")
    off = started(monkeypatch, domain, use_sim_time="false")
    assert {g["use_sim_time"] for g in on.includes.values()} == {"true"}
    assert {g["use_sim_time"] for g in off.includes.values()} == {"false"}


def test_the_files_names_and_model_are_given_on_even_when_empty(monkeypatch):
    seen = started(monkeypatch, "gazebo")
    assert seen.includes[JOINTS["gazebo"]] == {
        "late_params": "",
        "params": "",
        "names": "",
        "use_sim_time": "true",
    }
    assert seen.includes[MODEL] == {
        "names": "",
        "use_sim_time": "true",
        "model_arguments": "",
        "joint_states": "",
    }


def test_the_files_of_the_joint_node_and_the_model_of_the_simulator_pass_on(monkeypatch, tmp_path):
    one, two = tmp_path / "a.yaml", tmp_path / "b.yaml"
    one.write_text("gazebo_adapter:\n  ros__parameters: {max_duty: 0.5}\n")
    two.write_text("gazebo_adapter:\n  ros__parameters: {deadband: 0.1}\n")
    given = {
        "params": f"{one},{two}",
        "model_arguments": "sim:=harmonic mass_scale:=1.0",
        "model_joint_states": "gz/joint_states",
    }
    seen = started(monkeypatch, "gazebo", **given)
    assert seen.includes[JOINTS["gazebo"]]["params"] == f"{one},{two}"
    assert seen.includes[MODEL]["model_arguments"] == "sim:=harmonic mass_scale:=1.0"
    assert seen.includes[MODEL]["joint_states"] == "gz/joint_states"


def test_unity_setpoint_and_twist_modes_send_no_effort(monkeypatch):
    for mode in ("setpoint", "twist"):
        seen = started(monkeypatch, "unity", unity_control=mode)
        assert seen.late(JOINTS["unity"]) == {
            "unity_adapter": {"ros__parameters": {"publish_effort": False}}
        }
    assert started(monkeypatch, "unity").includes[JOINTS["unity"]]["late_params"] != ""


def test_unity_effort_mode_gives_the_adapter_no_file(monkeypatch):
    seen = started(monkeypatch, "unity", unity_control="effort")
    assert seen.includes[JOINTS["unity"]]["late_params"] == ""


def test_lockstep_gives_the_adapter_its_link_on_wall_time_and_the_model_the_clock(monkeypatch):
    given = {"unity_control": "effort", "lockstep": "true", "link": "rover"}
    seen = started(monkeypatch, "unity", **given)
    adapter = seen.late(JOINTS["unity"])["unity_adapter"]["ros__parameters"]
    assert adapter["lockstep"] is True and adapter["use_sim_time"] is False
    link = Path(get_package_share_directory("rover_unity")) / "config" / "links" / "rover.yaml"
    wanted = yaml.safe_load(link.read_text())["unity_adapter"]["ros__parameters"]
    assert {k: adapter[k] for k in wanted} == wanted
    assert {g["use_sim_time"] for g in seen.includes.values()} == {"true"}


def test_lockstep_without_a_link_sets_only_the_lockstep(monkeypatch):
    given = {"unity_control": "effort", "lockstep": "true"}
    adapter = started(monkeypatch, "unity", **given).late(JOINTS["unity"])
    assert adapter == {
        "unity_adapter": {"ros__parameters": {"lockstep": True, "use_sim_time": False}}
    }


@pytest.mark.parametrize(
    ("domain", "given", "match"),
    [
        ("unity", {"lockstep": "true"}, "unity_control:=effort"),
        ("unity", {"lockstep": "true", "unity_control": "twist"}, "unity_control:=effort"),
        ("gazebo", {"lockstep": "true", "unity_control": "effort"}, "domain:=unity"),
        ("hardware", {"lockstep": "true"}, "domain:=unity"),
        ("unity", {"link": "rover"}, "needs lockstep"),
        ("gazebo", {"link": "rover"}, "needs lockstep"),
        ("unity", {"unity_control": "effort", "lockstep": "true", "link": "nope"}, "link:=nope"),
    ],
)
def test_a_combination_that_is_not_unitys_lockstep_is_refused(monkeypatch, domain, given, match):
    with pytest.raises(RuntimeError, match=match):
        started(monkeypatch, domain, **given)


def test_unity_control_is_ignored_by_the_other_domains(monkeypatch):
    seen = started(monkeypatch, "gazebo", unity_control="twist")
    assert seen.includes[JOINTS["gazebo"]]["late_params"] == ""


def test_an_unknown_name_is_refused(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_val: x\n")
    with pytest.raises(RuntimeError, match="cmd_val"):
        started(monkeypatch, "hardware", names=str(names))
