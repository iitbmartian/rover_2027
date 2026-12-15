"""Mock, simulator and real rover start the same core through the same package launch files, with
the same shared files. Read from what mobility.launch.py includes; nothing is started."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import LogInfo
from rover_configs import ConfigFiles
from rover_drive_control.settings import PackageFiles
from rover_node_kit.node import topic_names as topics
from rover_safety.brake import brake_node

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"
spec = importlib.util.spec_from_file_location("mobility_launch", PATH)
mobility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mobility)

MOCK_PATH = Path(get_package_share_directory("rover_fakes")) / "launch" / "mock.launch.py"
mock_spec = importlib.util.spec_from_file_location("mock_launch", MOCK_PATH)
mock = importlib.util.module_from_spec(mock_spec)
mock_spec.loader.exec_module(mock)
# the mobility launch's targets and the mock launch's one
TARGETS = {**mobility.DOMAINS, **mock.MockStack().targets}

CORE = ["swerve_kinematics", "wheel_controller", "mobility_health", "wheel_odometry"]
# the package launch file of each target's adapter, and the real rover's own process
ADAPTER_FILE = {
    "gazebo": "rover_gazebo/adapter.launch.py",
    "unity": "rover_unity/adapter.launch.py",
    "mock": "rover_fakes/fakes.launch.py",
}
DRIVE = "rover_drive_control/mobility_nodes.launch.py"
SAFETY = "rover_safety/safety.launch.py"
TELEOP = "rover_teleop/teleop.launch.py"
MODEL = "rover_description/description.launch.py"


class Started:
    """What one start included (package/launch file -> its arguments) and ran itself (nodes)."""

    def __init__(self):
        self.includes = {}
        self.nodes = {}

    def args(self, launch_file):
        return self.includes[launch_file]

    def files(self, launch_file, argument="params"):
        """The file names of a comma separated argument."""
        text = self.includes[launch_file][argument]
        return [Path(p).name for p in text.split(",") if p]

    def late(self, launch_file):
        """{node: its parameters} of the late files of an include, which hold one block per node."""
        found = {}
        for path in self.includes[launch_file]["late_params"].split(","):
            if path:
                for node, block in yaml.safe_load(Path(path).read_text()).items():
                    found.setdefault(node, {}).update(block["ros__parameters"])
        return found

    def drive_nodes(self):
        return self.includes[DRIVE]["nodes"].split(",")


def started(monkeypatch, domain, **arguments):
    """The Started of a domain with the default arguments, and what is given."""
    seen = Started()

    def include(package, launch_file, **given):
        seen.includes[f"{package}/{launch_file}"] = {k: str(v) for k, v in given.items()}
        return LogInfo(msg=launch_file)

    monkeypatch.setattr(mobility, "include", include)
    monkeypatch.setattr(
        mobility, "Node", lambda **kw: seen.nodes.setdefault(kw.get("name", kw["executable"]), kw)
    )
    context = LaunchContext()
    for name, default, _, _ in mobility.ARGUMENTS:
        context.launch_configurations[name] = default
    context.launch_configurations.update({"publish_odom": "true", **arguments}, domain=domain)
    mobility.setup(context, TARGETS)
    return seen


def shared(domain, settings):
    """The target's files, the real rover with its directions."""
    directions = ["directions.yaml"] if domain == "real" else []
    return [settings, *directions]


@pytest.mark.parametrize("domain", list(TARGETS))
def test_every_target_runs_the_same_core_with_the_shared_files(monkeypatch, domain):
    seen = started(monkeypatch, domain)
    settings = Path(TARGETS[domain].settings).name
    assert seen.drive_nodes()[0] == "swerve_kinematics"
    assert set(seen.drive_nodes()) <= set(CORE)
    assert seen.args(DRIVE)["model"] == "true"
    assert seen.files(DRIVE) == shared(domain, settings)
    assert SAFETY in seen.includes and "twist_mux" in seen.nodes
    assert (MODEL in seen.includes) == (domain != "gazebo")  # sim.launch.py owns gazebo's model


@pytest.mark.parametrize("domain", list(TARGETS))
def test_each_target_has_its_own_adapter(monkeypatch, domain):
    seen = started(monkeypatch, domain)
    if domain == "real":  # one process of two packages, in rover_bringup
        node = seen.nodes["drive_adapter"]
        assert node["package"] == "rover_bringup" and "name" not in node
        assert not set(ADAPTER_FILE.values()) & set(seen.includes)
    else:
        assert ADAPTER_FILE[domain] in seen.includes
        # the adapter's launch file owns the settings file: only the files after it are given
        assert seen.files(ADAPTER_FILE[domain]) == []
        # the simulator publishes /clock, so the Gazebo adapter follows it; the others use wall time
        clock = "true" if domain == "gazebo" else "false"
        assert seen.args(ADAPTER_FILE[domain])["use_sim_time"] == clock


def test_the_mock_adapter_is_the_node_of_fakes_launch(monkeypatch):
    assert (
        started(monkeypatch, "mock").args("rover_fakes/fakes.launch.py")["node"] == "mock_adapter"
    )


@pytest.mark.parametrize("name,value", [("max_speed", 2.0), ("min_turn_radius", 0.5)])
def test_a_file_that_loosens_a_limit_is_refused(monkeypatch, tmp_path, name, value):
    extra = tmp_path / "extra.yaml"
    extra.write_text(f"/**:\n  ros__parameters:\n    {name}: {value}\n")
    with pytest.raises(RuntimeError, match=name):
        started(monkeypatch, "mock", extra_params=str(extra))


@pytest.mark.parametrize("domain", list(TARGETS))
def test_wheel_odometry_starts_by_itself_where_no_simulator_owns_odom(monkeypatch, domain):
    seen = started(monkeypatch, domain, publish_odom="auto")
    assert ("wheel_odometry" in seen.drive_nodes()) == (domain != "gazebo")


def test_wheel_odometry_publishes_tf_in_the_files_of_the_targets_without_an_estimator():
    shared_file = ConfigFiles().path("mobility/nodes/odometry.yaml")
    assert (
        yaml.safe_load(shared_file.read_text())["wheel_odometry"]["ros__parameters"]["publish_tf"]
        is False
    )
    owners = [
        domain
        for domain, target in TARGETS.items()
        if "wheel_odometry" in yaml.safe_load(Path(target.file()).read_text())
    ]
    assert sorted(owners) == ["mock", "real", "unity"]


def test_a_state_estimator_takes_odom_from_wheel_odometry(monkeypatch):
    seen = started(monkeypatch, "unity", estimation="true", publish_odom="auto")
    assert seen.late(DRIVE)["wheel_odometry"] == {"publish_tf": False}


def test_a_file_may_lower_a_limit(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("swerve_kinematics:\n  ros__parameters:\n    max_speed: 0.3\n")
    seen = started(monkeypatch, "mock", extra_params=str(extra))
    assert seen.files(DRIVE)[-1] == "slow.yaml"


@pytest.mark.parametrize("domain", list(TARGETS))
def test_teleop_takes_the_targets_overrides_on_wall_time(monkeypatch, domain):
    settings = Path(TARGETS[domain].settings).name
    seen = started(monkeypatch, domain, input="joy")
    assert seen.args(TELEOP)["input"] == "joy"
    assert seen.files(TELEOP) == shared(domain, settings)
    assert seen.args(TELEOP)["use_sim_time"] == "false"


def test_no_input_starts_no_teleop(monkeypatch):
    assert TELEOP not in started(monkeypatch, "mock", input="none").includes


def test_a_targets_top_speed_is_what_full_stick_means(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("/**:\n  ros__parameters:\n    max_speed: 0.3\n")
    seen = started(monkeypatch, "mock", input="keyboard", extra_params=str(extra))
    # the later file wins, for the teleop that sends and the solver that clips
    for launch_file in (TELEOP, DRIVE, SAFETY):
        assert seen.files(launch_file)[-1] == "slow.yaml"


def test_the_names_file_lists_every_name_of_the_code():
    names = ConfigFiles().path("mobility/names.yaml")
    given = yaml.safe_load(names.read_text())["names"]
    code = {v for k, v in vars(topics).items() if k.isupper() and isinstance(v, str)}
    for node in CORE:  # the names behind the drive nodes' placeholders
        code |= {exact for _, exact in PackageFiles().remappings(node)}
    code |= {brake_node.BRAKE_SRV, "joy"}
    teleop = Path(get_package_share_directory("rover_teleop")) / "config" / "names.yaml"
    code.add(yaml.safe_load(teleop.read_text())["/**"]["ros__parameters"]["context_topic"])
    assert set(given) == code
    assert all(old == new for old, new in given.items()), "the defaults rename nothing"


def test_a_renamed_topic_is_given_to_every_part(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_vel: rover/cmd_vel\n")
    seen = started(monkeypatch, "mock", names=str(names), input="keyboard")
    for launch_file, given in seen.includes.items():
        if "names" in given:  # the package launch files read it with NodeSettings
            renamed = yaml.safe_load(Path(given["names"]).read_text())["names"]
            assert renamed == {"cmd_vel": "rover/cmd_vel"}, launch_file
    assert {DRIVE, SAFETY, TELEOP, MODEL, ADAPTER_FILE["mock"]} <= set(seen.includes)
    assert seen.nodes["twist_mux"]["remappings"] == [
        ("cmd_vel_out", "rover/cmd_vel"),
        ("cmd_vel", "rover/cmd_vel"),
    ]


def test_without_a_renamed_name_no_names_file_is_given(monkeypatch):
    seen = started(monkeypatch, "mock", input="keyboard")
    assert {given["names"] for given in seen.includes.values() if "names" in given} == {""}


def test_an_unknown_name_is_refused(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_val: x\n")
    with pytest.raises(RuntimeError, match="cmd_val"):
        started(monkeypatch, "mock", names=str(names))


def test_unity_setpoint_mode_lets_unity_run_the_wheel_loops(monkeypatch):
    seen = started(monkeypatch, "unity")
    assert seen.late(DRIVE) == {
        "wheel_controller": {"remote": True},
        "mobility_health": {"remote": True},  # no effort comes here, so none is judged
    }
    assert seen.late(ADAPTER_FILE["unity"]) == {"unity_adapter": {"publish_effort": False}}


def test_unity_effort_mode_runs_the_wheel_loops_here(monkeypatch):
    seen = started(monkeypatch, "unity", unity_control="effort")
    assert seen.late(DRIVE) == {} and seen.late(ADAPTER_FILE["unity"]) == {}


def test_unity_twist_mode_runs_only_the_owner_of_the_steering_modes(monkeypatch):
    seen = started(monkeypatch, "unity", unity_control="twist", input="joy")
    assert seen.drive_nodes() == ["swerve_kinematics"]
    assert seen.args(TELEOP)["input"] == "joy"
    assert seen.late(ADAPTER_FILE["unity"]) == {"unity_adapter": {"publish_effort": False}}


def test_unity_control_is_ignored_by_the_other_targets(monkeypatch):
    seen = started(monkeypatch, "mock", unity_control="twist")
    assert seen.drive_nodes() == CORE


@pytest.mark.parametrize("domain", list(TARGETS))
def test_every_target_starts_the_brake_owner_without_a_teleop(monkeypatch, domain):
    seen = started(monkeypatch, domain, input="none")
    assert seen.args(SAFETY)["use_sim_time"] == "false"
    assert seen.files(SAFETY) == shared(domain, Path(TARGETS[domain].settings).name)
    assert TELEOP not in seen.includes


def test_the_real_adapter_is_one_process_with_one_target_file_and_the_directions_of_both(
    monkeypatch, tmp_path
):
    extra = tmp_path / "extra.yaml"
    extra.write_text("drive_sensor:\n  ros__parameters:\n    source_timeout: 0.2\n")
    node = started(monkeypatch, "real", extra_params=str(extra)).nodes["drive_adapter"]
    names = [Path(p).name for p in node["parameters"] if isinstance(p, str)]
    owners = ["board_health.yaml"]
    directions = ["directions.yaml", "directions.yaml"]
    wanted = ["can_topics.yaml", "limits.yaml", *owners, "real_drive.yaml", *directions]
    wanted.append("extra.yaml")
    assert names == wanted
    assert node["parameters"][-1] == {"use_sim_time": False}
    own = [p for p in node["parameters"] if str(p).endswith("directions.yaml")]
    assert own == [
        mobility.share(p, "config", "directions.yaml") for p in ("rover_actuators", "rover_sensors")
    ]
    real = Path(next(p for p in node["parameters"] if "real_drive" in str(p)))
    assert real.parent.name == "targets"


def test_the_mobility_launch_offers_no_mock_and_asks_for_the_domain():
    domain = next(a for a in mobility.declared_arguments() if a.name == "domain")
    assert domain.default_value is None
    assert sorted(domain.choices) == ["gazebo", "real", "unity"]


ARM = "rover_arm_control/arm_nodes.launch.py"


@pytest.mark.parametrize("domain", list(TARGETS))
def test_arm_starts_the_arm_controls_with_the_targets_overrides_on_wall_time(monkeypatch, domain):
    settings = Path(TARGETS[domain].settings).name
    seen = started(monkeypatch, domain, input="joy", arm="true")
    assert seen.files(ARM) == shared(domain, settings)
    assert seen.args(ARM)["use_sim_time"] == "false"


def test_without_arm_no_arm_controls_start(monkeypatch):
    assert ARM not in started(monkeypatch, "mock", input="joy").includes


GEOMETRY_NODES = ["swerve_kinematics", "wheel_odometry", "model_joints"]


def test_the_old_rover_is_the_default_and_changes_no_file(monkeypatch):
    seen = started(monkeypatch, "unity")
    assert seen.files(DRIVE) == ["unity_drive.yaml"]
    assert seen.args(MODEL)["rover_model"] == "old"
    assert "kinematics_file" not in str(seen.late(DRIVE))


def test_rover_model_v82_picks_its_geometry_gains_and_model(monkeypatch):
    seen = started(monkeypatch, "unity", rover_model="v82")
    assert seen.files(DRIVE) == ["unity_drive.yaml", "unity_drive_v82.yaml"]
    for node in GEOMETRY_NODES:
        path = Path(seen.late(DRIVE)[node]["kinematics_file"])
        assert path.parts[-3:] == ("config", "v82", "rover_kinematics.yaml") and path.is_file()
    # the setpoint mode settings stay
    assert seen.late(DRIVE)["wheel_controller"] == {"remote": True}
    assert seen.late(ADAPTER_FILE["unity"])["unity_adapter"] == {
        "publish_effort": False,
        "rover_model": "v82",
    }
    assert seen.args(MODEL)["rover_model"] == "v82"


def test_rover_model_v82_keeps_the_lockstep_settings_of_the_adapter(monkeypatch):
    seen = started(
        monkeypatch,
        "unity",
        rover_model="v82",
        unity_control="effort",
        lockstep="true",
        link="rover",
    )
    adapter = seen.late(ADAPTER_FILE["unity"])["unity_adapter"]
    assert (
        adapter["lockstep"] is True
        and adapter["rover_model"] == "v82"
        and adapter["link"]["fb_rate"]
    )


def test_rover_model_v82_in_gazebo_picks_its_geometry_and_gains(monkeypatch):
    seen = started(monkeypatch, "gazebo", rover_model="v82")
    assert seen.files(DRIVE) == ["gazebo_drive.yaml", "gazebo_drive_v82.yaml"]
    late = seen.late(ADAPTER_FILE["gazebo"])["gazebo_adapter"]
    for path in [late["kinematics_file"]] + [
        seen.late(DRIVE)[node]["kinematics_file"] for node in GEOMETRY_NODES
    ]:
        assert Path(path).parts[-3:] == ("config", "v82", "rover_kinematics.yaml")


def test_rover_model_v82_reaches_the_gazebo_simulator(monkeypatch):
    seen = started(monkeypatch, "gazebo", rover_model="v82", include_sim="true")
    assert seen.args("rover_bringup/sim.launch.py")["rover_model"] == "v82"


@pytest.mark.parametrize("domain", [d for d in TARGETS if d not in ("unity", "gazebo")])
def test_rover_model_v82_is_for_the_simulators(monkeypatch, domain):
    with pytest.raises(RuntimeError, match="domain:=unity or gazebo"):
        started(monkeypatch, domain, rover_model="v82")


def test_rover_model_v82_refuses_the_estimator_which_has_the_old_geometry(monkeypatch):
    with pytest.raises(RuntimeError, match="estimation"):
        started(monkeypatch, "unity", rover_model="v82", estimation="true")


def test_rover_model_offers_the_two_rovers():
    choices = {name: values for name, _, values, _ in mobility.ARGUMENTS}
    assert choices["rover_model"] == ["old", "v82"]
