"""The drive files of configs/mobility exist, hold the block of their node, and agree where two
nodes follow one value. Needs no ROS: the node table is read from settings.py as text."""

import ast
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigFiles  # noqa: E402

pytestmark = pytest.mark.unit

SETTINGS = REPO / "src/controls/mobility/rover_drive_control/rover_drive_control/settings.py"
FILES = ConfigFiles(share=None)


def tuned_files():
    """TUNED_FILES of settings.py: node name -> path below configs/."""
    for statement in ast.parse(SETTINGS.read_text(encoding="utf-8")).body:
        if isinstance(statement, ast.Assign) and statement.targets[0].id == "TUNED_FILES":
            return ast.literal_eval(statement.value)
    raise AssertionError("settings.py has no TUNED_FILES")


def parameters(relative, node):
    data = yaml.safe_load(FILES.path(relative).read_text(encoding="utf-8"))
    assert list(data) == [node], f"{relative} must hold the block of {node} only"
    return data[node]["ros__parameters"]


def node_parameters(node):
    return parameters(tuned_files()[node], node)


NODES = ["swerve_kinematics", "wheel_controller", "wheel_odometry"]


@pytest.mark.parametrize("node", NODES)
def test_every_node_file_exists_and_holds_the_block_of_its_node(node):
    relative = tuned_files()[node]
    assert relative.startswith("mobility/nodes/")
    assert node_parameters(node)


def test_the_node_folder_holds_the_files_of_the_table_and_no_other():
    listed = {Path(p).name for p in tuned_files().values()}
    found = {p.name for p in (REPO / "configs/mobility/nodes").glob("*.yaml")}
    assert found == listed


def test_the_names_and_the_mux_load():
    names = yaml.safe_load(FILES.path("mobility/names.yaml").read_text(encoding="utf-8"))["names"]
    assert names and all(isinstance(v, str) for v in names.values())
    mux = yaml.safe_load(FILES.path("mobility/mux.yaml").read_text(encoding="utf-8"))
    assert "topics" in mux["twist_mux"]["ros__parameters"]


def blocks(relative):
    return yaml.safe_load(FILES.path(relative).read_text(encoding="utf-8"))


def constant(name):
    """A string constant of settings.py, read as text."""
    for statement in ast.parse(SETTINGS.read_text(encoding="utf-8")).body:
        if isinstance(statement, ast.Assign) and statement.targets[0].id == name:
            return ast.literal_eval(statement.value)
    raise AssertionError(f"settings.py has no {name}")


def test_the_limits_file_holds_the_five_limits_of_every_node():
    assert constant("LIMITS_FILE") == "mobility/limits.yaml"
    limits = blocks("mobility/limits.yaml")["/**"]["ros__parameters"]
    assert sorted(limits) == [
        "max_speed",
        "max_spin_rate",
        "max_yaw_rate",
        "min_turn_radius",
        "steer_limit",
    ]
    assert all(isinstance(value, float) and value > 0.0 for value in limits.values())


def test_no_file_sets_a_brake_timeout():
    """Only a person engages the brake, so no node counts a silent brake as engaged."""
    for path in (REPO / "configs/mobility").rglob("*.yaml"):
        for node, block in yaml.safe_load(path.read_text(encoding="utf-8")).items():
            if isinstance(block, dict) and "ros__parameters" in block:
                assert "brake_timeout" not in block["ros__parameters"], (path.name, node)


def test_the_wheel_joints_hold_the_health_pair():
    joints = blocks("joints/mobility/wheels.yaml")["wheel_joints"]["ros__parameters"]
    assert (joints["require_health"], joints["health_timeout"]) == (True, 2.0)
    assert not (REPO / "configs/mobility/board_health.yaml").exists()


PARAMETERS = REPO / "configs/mobility/parameters"


def test_the_parameters_folder_holds_the_three_targets_and_the_two_unity_modes():
    found = sorted(p.stem for p in PARAMETERS.glob("*.yaml"))
    assert found == ["gazebo", "hardware", "unity", "unity_effort", "unity_lockstep"]
    assert not (REPO / "configs/mobility/targets").exists()


@pytest.mark.parametrize("name", ["hardware", "gazebo", "unity"])
def test_a_target_is_one_file_with_a_block_per_drive_node_that_has_values(name):
    given = blocks(f"mobility/parameters/{name}.yaml")
    assert sorted(given) == ["wheel_controller", "wheel_odometry"]


def test_the_tf_of_the_odometry_is_wheel_odometrys_where_no_estimator_runs_by_itself():
    shared = blocks("mobility/nodes/odometry.yaml")["wheel_odometry"]["ros__parameters"]
    assert shared["publish_tf"] is False
    owns = {
        name: blocks(f"mobility/parameters/{name}.yaml")["wheel_odometry"]["ros__parameters"][
            "publish_tf"
        ]
        for name in ("hardware", "gazebo", "unity")
    }
    assert owns == {"hardware": True, "gazebo": False, "unity": True}


def wheel_controller(name):
    return blocks(f"mobility/parameters/{name}.yaml")["wheel_controller"]["ros__parameters"]


def test_unity_runs_the_wheel_loops_by_default_and_the_modes_bring_them_here():
    loops = blocks("mobility/nodes/loops.yaml")["wheel_controller"]["ros__parameters"]
    assert loops["remote"] is False and loops["sync_to_feedback"] is False
    assert wheel_controller("unity")["remote"] is True
    assert wheel_controller("unity_effort") == {"remote": False}
    assert wheel_controller("unity_lockstep") == {"remote": False, "sync_to_feedback": True}
    assert "remote" not in wheel_controller("hardware")
    assert "remote" not in wheel_controller("gazebo")


def test_the_simulator_files_of_the_packages_keep_the_adapter_block_only():
    for package, adapter in (("rover_gazebo", "gazebo"), ("rover_unity", "unity")):
        path = REPO / f"src/simulation/{package}/config/{adapter}_drive.yaml"
        assert list(yaml.safe_load(path.read_text(encoding="utf-8"))) == [f"{adapter}_adapter"]


def test_the_wheel_hardware_is_in_the_joints_folder_only():
    given = blocks("joints/mobility/wheels.yaml")["wheel_joints"]["ros__parameters"]
    assert {"source_timeout", "feedback_max_wait", "drive_speed_new_weight"} <= set(given)
    assert {"update_rate", "command_depth", "max_duty", "steer", "drive"} <= set(given)
    assert {"encoder_counts_per_motor_turn", "gear_ratio"} <= set(given["drive"])


@pytest.mark.parametrize("wheel", ["fr", "fl", "br", "bl"])
@pytest.mark.parametrize("kind", ["steer", "drive"])
def test_every_motor_of_the_rover_has_its_own_gains_and_deadband(wheel, kind):
    shared = blocks("mobility/nodes/loops.yaml")["wheel_controller"]["ros__parameters"][kind]
    own = wheel_controller("hardware")[f"{wheel}_{kind}"]
    assert set(shared) - {"zero_setpoint_eps"} == set(own)
    joints = blocks("joints/mobility/wheels.yaml")["wheel_joints"]["ros__parameters"]["joints"]
    assert "deadband" in joints[f"{wheel}_{kind}"]


def test_the_joint_plants_are_in_the_plant_package_and_not_in_the_motors_file():
    plants = REPO / "src/simulation/rover_motor_model/config/joint_plants.yaml"
    given = yaml.safe_load(plants.read_text(encoding="utf-8"))["joint_plants"]
    assert sorted(given) == ["drive_plant", "steer_plant"]
    for plant in given.values():
        assert sorted(plant) == ["coulomb", "inertia", "viscous"]
    motors = REPO / "src/description/rover_description/config/rover_motors.yaml"
    assert not {"drive_plant", "steer_plant"} & set(
        yaml.safe_load(motors.read_text(encoding="utf-8"))["rover_motors"]
    )
