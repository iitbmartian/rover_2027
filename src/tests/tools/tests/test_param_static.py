"""The static dump on the real tree: every target lists the drive nodes, with a file per value."""

import sys
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS / "param_dump"))
import param_dump  # noqa: E402
from dump_static import StaticDump  # noqa: E402

pytestmark = pytest.mark.unit

REPO = TOOLS.parents[2]
DRIVE = {
    "swerve_kinematics",
    "wheel_controller",
    "brake",
    "twist_mux",
}


@pytest.fixture(scope="module")
def dumps():
    return StaticDump(REPO)


@pytest.mark.parametrize("target", ["mock", "gazebo", "unity", "real", "bench"])
def test_each_target_has_the_drive_nodes(dumps, target):
    result = dumps.dump(target)
    names = {name.lstrip("/") for name in result["nodes"]}
    assert result["mode"] == "static"
    assert names >= DRIVE
    assert {"teleop_rover_gui", "teleop_joy"} <= names


def test_a_value_names_its_file_and_the_clock_is_launch_set(dumps):
    node = dumps.dump("gazebo")["nodes"]["/wheel_controller"]
    assert node["parameters"]["use_sim_time"] is True
    assert node["origins"]["use_sim_time"] == "launch argument"
    assert any(o.endswith("loops.yaml") for o in node["origins"].values())


def test_odometry_runs_on_every_target_and_gazebo_leaves_the_transform_to_the_estimator(dumps):
    assert "/wheel_odometry" in dumps.dump("real")["nodes"]
    gazebo = dumps.dump("gazebo")["nodes"]["/wheel_odometry"]["parameters"]
    assert gazebo["publish_tf"] is False


def test_the_command_writes_one_json_per_target(tmp_path):
    assert param_dump.main(["static", "--out", str(tmp_path), "--targets", "mock,real"]) == 0
    assert sorted(p.name for p in tmp_path.glob("*.json")) == ["mock.json", "real.json"]
    assert param_dump.main(["compare", str(tmp_path), str(tmp_path)]) == 0


def test_the_stand_ins_give_the_real_launch_modules_back():
    import launch.actions
    from dump_stubs import LaunchStubs, PackageMap

    real = sys.modules["launch.actions"]
    with LaunchStubs(PackageMap(TOOLS.parents[2])):
        assert sys.modules["launch.actions"] is not real
    assert sys.modules["launch.actions"] is real is launch.actions
