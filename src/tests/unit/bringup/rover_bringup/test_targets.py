"""Mock, simulator and real rover start the same controls with the same shared files, and nothing
that has a launch file of its own. Read from what mobility.launch.py starts; nothing runs."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo
from rover_configs import ConfigFiles
from rover_drive_control.settings import PackageFiles
from rover_node_kit.node import topic_names as topics
from rover_teleop.brake import brake_node

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_bringup")) / "launch" / "mobility.launch.py"
spec = importlib.util.spec_from_file_location("mobility_launch", PATH)
mobility = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mobility)

FAKES = Path(get_package_share_directory("rover_fakes")) / "launch"
mock_spec = importlib.util.spec_from_file_location("mock_launch", FAKES / "mock.launch.py")
mock = importlib.util.module_from_spec(mock_spec)
mock_spec.loader.exec_module(mock)
bench_spec = importlib.util.spec_from_file_location("bench_launch", FAKES / "bench.launch.py")
bench = importlib.util.module_from_spec(bench_spec)
bench_spec.loader.exec_module(bench)

CORE = ["swerve_kinematics", "wheel_controller", "wheel_odometry"]
OWN_FILE = {
    "swerve_kinematics": "steering",
    "wheel_controller": "loops",
    "wheel_odometry": "odometry",
}
MOCK = mock.MockStack()
# the option of `parameters`, and the file it names
TARGETS = {
    "hardware": "hardware.yaml",
    "gazebo": "gazebo.yaml",
    "unity": "unity.yaml",
    "mock": "mock_drive.yaml",
}


class Started:
    """What one start ran itself (nodes)."""

    def __init__(self):
        self.nodes = {}

    def node_files(self, node):
        """The file names a node loads before the clock."""
        given = self.nodes[node]["parameters"]
        clock = next(i for i, entry in enumerate(given) if isinstance(entry, dict))
        return [Path(p).name for p in given[:clock]]

    def clock(self, node):
        """The use_sim_time a node is given."""
        return next(e for e in self.nodes[node]["parameters"] if isinstance(e, dict))

    def node_late(self, node):
        """{node: its parameters} of the files a node loads after the clock."""
        given = self.nodes[node]["parameters"]
        clock = next(i for i, entry in enumerate(given) if isinstance(entry, dict))
        found = {}
        for path in given[clock + 1 :]:
            for name, block in yaml.safe_load(Path(path).read_text()).items():
                found[name] = block["ros__parameters"]
        return found

    def drive_nodes(self):
        return [n for n in self.nodes if n in CORE]


def file_of(parameters):
    """Path of the parameters file of an option."""
    return launch_of(parameters).settings_file(parameters)


def launch_of(parameters):
    """The launch that has the option `parameters`: the mock's own or the public one."""
    return MOCK.launch if parameters == "mock" else mobility.MobilityLaunch()


def started(monkeypatch, parameters, **arguments):
    """The Started of a parameters option with the default arguments, and what is given."""
    seen = Started()
    module = MOCK.mobility if parameters == "mock" else mobility
    monkeypatch.setattr(
        module, "Node", lambda **kw: seen.nodes.setdefault(kw.get("name", kw["executable"]), kw)
    )
    launch = launch_of(parameters)
    context = LaunchContext()
    for declared in launch.arguments():
        declared.execute(context)
    context.launch_configurations.update({"parameters": parameters, **arguments})
    launch.setup(context)
    return seen


@pytest.mark.parametrize("parameters", list(TARGETS))
def test_every_target_runs_the_same_core_with_the_shared_files(monkeypatch, parameters):
    seen = started(monkeypatch, parameters)
    assert seen.drive_nodes() == CORE
    for node, file in OWN_FILE.items():
        assert seen.node_files(node) == ["limits.yaml", f"{file}.yaml", TARGETS[parameters]]
        assert seen.nodes[node]["package"] == "rover_drive_control"
    assert set(seen.nodes) == {"twist_mux", *CORE}


def test_the_mobility_launch_includes_nothing_and_has_no_domain_or_adapter_argument():
    names = {a.name for a in mobility.MobilityLaunch().arguments()}
    assert names == {
        "parameters",
        "publish_odom",
        "publish_tf",
        "use_sim_time",
        "extra_params",
        "names",
        "drive_nodes",
    }
    assert not hasattr(mobility, "IncludeLaunchDescription")


def test_the_parameters_are_the_three_targets_and_default_to_the_real_rover():
    declared = {a.name: a for a in mobility.MobilityLaunch().arguments()}["parameters"]
    assert list(declared.choices) == ["hardware", "gazebo", "unity"]
    assert declared.default_value[0].text == "hardware"


@pytest.mark.parametrize("name", ["hardware", "gazebo", "unity"])
def test_the_file_of_each_option_is_in_the_parameters_folder(name):
    path = Path(mobility.MobilityLaunch().settings_file(name))
    assert path == ConfigFiles().path(f"mobility/parameters/{name}.yaml")
    assert path.is_file()


def test_the_mock_is_no_public_option_and_has_its_own_file():
    assert MOCK.launch.settings_file("mock").endswith("mock_drive.yaml")
    with pytest.raises(FileNotFoundError):
        mobility.MobilityLaunch().settings_file("mock")


@pytest.mark.parametrize("parameters", list(TARGETS))
def test_wheel_odometry_runs_everywhere_and_publish_odom_false_stops_it(monkeypatch, parameters):
    assert started(monkeypatch, parameters).drive_nodes() == CORE
    seen = started(monkeypatch, parameters, publish_odom="false")
    assert seen.drive_nodes() == ["swerve_kinematics", "wheel_controller"]


def test_the_odometry_of_a_simulator_publishes_no_tf_in_its_file_and_the_others_do():
    def publish_tf(name):
        given = yaml.safe_load(Path(file_of(name)).read_text())
        return given["wheel_odometry"]["ros__parameters"]["publish_tf"]

    shared_file = ConfigFiles().path("mobility/nodes/odometry.yaml")
    shared = yaml.safe_load(shared_file.read_text())["wheel_odometry"]["ros__parameters"]
    assert shared["publish_tf"] is False
    assert {n: publish_tf(n) for n in TARGETS} == {
        "hardware": True,
        "gazebo": False,
        "unity": True,
        "mock": True,
    }


def test_a_state_estimator_takes_odom_from_wheel_odometry(monkeypatch):
    seen = started(monkeypatch, "unity", publish_tf="false")
    assert seen.node_late("wheel_odometry") == {"wheel_odometry": {"publish_tf": False}}
    assert seen.node_late("wheel_controller") == {} and seen.node_late("swerve_kinematics") == {}
    assert started(monkeypatch, "unity").node_late("wheel_odometry") == {}


def test_publish_tf_false_without_odometry_writes_no_file(monkeypatch):
    seen = started(monkeypatch, "unity", publish_tf="false", publish_odom="false")
    assert seen.drive_nodes() == ["swerve_kinematics", "wheel_controller"]


@pytest.mark.parametrize("parameters", ["hardware", "gazebo", "unity", "mock"])
def test_the_clock_is_the_simulators_for_gazebo_only_and_use_sim_time_overrides(
    monkeypatch, parameters
):
    on = parameters == "gazebo"
    seen = started(monkeypatch, parameters)
    assert {seen.clock(n)["use_sim_time"] for n in CORE} == {on}
    assert seen.nodes["twist_mux"]["parameters"][-1] == {"use_sim_time": False}
    again = started(monkeypatch, parameters, use_sim_time="true" if not on else "false")
    assert {again.clock(n)["use_sim_time"] for n in CORE} == {not on}
    # a simulator's mux stays on wall time, as the people and the teleop are
    assert again.nodes["twist_mux"]["parameters"][-1] == {"use_sim_time": False}


@pytest.mark.parametrize("name,value", [("max_speed", 2.0), ("min_turn_radius", 0.5)])
def test_a_file_that_loosens_a_limit_is_refused(monkeypatch, tmp_path, name, value):
    extra = tmp_path / "extra.yaml"
    extra.write_text(f"/**:\n  ros__parameters:\n    {name}: {value}\n")
    with pytest.raises(RuntimeError, match=name):
        started(monkeypatch, "mock", extra_params=str(extra))


def test_a_file_may_lower_a_limit_and_loads_after_the_parameters_file(monkeypatch, tmp_path):
    extra = tmp_path / "slow.yaml"
    extra.write_text("swerve_kinematics:\n  ros__parameters:\n    max_speed: 0.3\n")
    seen = started(monkeypatch, "mock", extra_params=str(extra))
    assert seen.node_files("swerve_kinematics")[-2:] == ["mock_drive.yaml", "slow.yaml"]


def test_the_two_modes_of_unity_are_files_for_extra_params(monkeypatch):
    effort = ConfigFiles().path("mobility/parameters/unity_effort.yaml")
    lockstep = ConfigFiles().path("mobility/parameters/unity_lockstep.yaml")
    seen = started(monkeypatch, "unity", extra_params=str(effort))
    assert seen.node_files("wheel_controller") == [
        "limits.yaml",
        "loops.yaml",
        "unity.yaml",
        "unity_effort.yaml",
    ]
    seen = started(monkeypatch, "unity", extra_params=str(lockstep), use_sim_time="true")
    assert seen.node_files("wheel_controller")[-1] == "unity_lockstep.yaml"
    assert seen.clock("wheel_controller") == {"use_sim_time": True}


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


def test_a_renamed_topic_is_given_to_the_mux_and_the_drive_nodes(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_vel: rover/cmd_vel\n")
    seen = started(monkeypatch, "mock", names=str(names))
    assert seen.nodes["twist_mux"]["remappings"] == [
        ("cmd_vel_out", "rover/cmd_vel"),
        ("cmd_vel", "rover/cmd_vel"),
    ]
    steering = seen.nodes["swerve_kinematics"]["remappings"]
    assert "rover/cmd_vel" in dict(steering).values() and "cmd_vel" not in dict(steering).values()


def test_an_unknown_name_is_refused(monkeypatch, tmp_path):
    names = tmp_path / "names.yaml"
    names.write_text("names:\n  cmd_val: x\n")
    with pytest.raises(RuntimeError, match="cmd_val"):
        started(monkeypatch, "mock", names=str(names))


def test_drive_nodes_starts_the_loops_without_swerve_kinematics(monkeypatch):
    # another program sends the wheel setpoints itself
    seen = started(monkeypatch, "hardware", drive_nodes="wheel_controller,wheel_odometry")
    assert seen.drive_nodes() == ["wheel_controller", "wheel_odometry"]


def test_unity_following_cmd_vel_runs_swerve_kinematics_alone(monkeypatch):
    seen = started(monkeypatch, "unity", drive_nodes="swerve_kinematics")
    assert seen.drive_nodes() == ["swerve_kinematics"]


def test_empty_drive_nodes_starts_every_drive_node(monkeypatch):
    assert started(monkeypatch, "hardware", drive_nodes="").drive_nodes() == CORE


@pytest.mark.parametrize("name", ["wheel_controler", "mobility_health", "twist_mux"])
def test_a_drive_node_that_is_not_started_is_refused(monkeypatch, name):
    with pytest.raises(RuntimeError, match=f"drive_nodes: {name}"):
        started(monkeypatch, "hardware", drive_nodes=name)


def test_wheel_odometry_is_refused_by_drive_nodes_when_publish_odom_is_false(monkeypatch):
    with pytest.raises(RuntimeError, match="drive_nodes: wheel_odometry"):
        started(monkeypatch, "hardware", publish_odom="false", drive_nodes="wheel_odometry")


def stand_start(monkeypatch, stand):
    """What a test stand includes, in order, as (launch file, arguments), then its nodes."""
    seen = []
    include = lambda package, file, **given: seen.append((file, given)) or LogInfo(msg=file)  # noqa: E731
    monkeypatch.setattr(stand, "include", include)
    monkeypatch.setattr(stand.mobility, "Node", lambda **kw: seen.append((kw["name"], kw)) or kw)
    context = LaunchContext()
    for action in stand.description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    stand.setup(context)
    return seen


@pytest.mark.parametrize(
    ("stand", "parts"),
    [
        (mock.MockStack, ["description.launch.py", "fakes.launch.py", "teleop.launch.py"]),
        (
            bench.BenchStack,
            ["fakes.launch.py", "boards.launch.py", "joints.launch.py", "teleop.launch.py"],
        ),
    ],
)
def test_a_test_stand_starts_its_wheels_and_the_brake_before_the_controls(
    monkeypatch, stand, parts
):
    stack = stand()
    seen = stand_start(monkeypatch, stack)
    assert [file for file, _ in seen[: len(parts)]] == parts
    teleop = dict(seen)["teleop.launch.py"]
    assert teleop["input"] == "none" and teleop["use_sim_time"] == "false"
    assert Path(teleop["params"]).name == TARGETS[stack.default]


def test_the_mock_adapter_and_the_model_get_what_the_controls_get(monkeypatch):
    seen = dict(stand_start(monkeypatch, mock.MockStack()))
    assert seen["fakes.launch.py"]["node"] == "mock_adapter"
    for file in ("fakes.launch.py", "description.launch.py"):
        assert (seen[file]["names"], seen[file]["use_sim_time"]) == ("", "false")
    assert seen["fakes.launch.py"]["params"] == "" and seen["fakes.launch.py"]["late_params"] == ""


def test_the_bench_runs_the_joints_of_the_hardware_with_the_model(monkeypatch):
    seen = dict(stand_start(monkeypatch, bench.BenchStack()))
    joints = seen["joints.launch.py"]
    assert joints["domain"] == "hardware" and joints["use_sim_time"] == "false"
    assert (joints["model_arguments"], joints["model_joint_states"]) == ("", "")
