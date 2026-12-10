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


NODES = ["swerve_kinematics", "wheel_controller", "wheel_odometry", "mobility_health"]


@pytest.mark.parametrize("node", NODES)
def test_every_node_file_exists_and_holds_the_block_of_its_node(node):
    relative = tuned_files()[node]
    assert relative.startswith("mobility/nodes/")
    assert node_parameters(node)


def extra_files():
    """EXTRA_FILES of settings.py: node name -> more files below configs/."""
    for statement in ast.parse(SETTINGS.read_text(encoding="utf-8")).body:
        if isinstance(statement, ast.Assign) and statement.targets[0].id == "EXTRA_FILES":
            return ast.literal_eval(statement.value)
    return {}


def test_the_node_folder_holds_the_files_of_the_table_and_no_other():
    listed = {Path(p).name for p in tuned_files().values()}
    listed |= {Path(p).name for files in extra_files().values() for p in files}
    found = {p.name for p in (REPO / "configs/mobility/nodes").glob("*.yaml")}
    assert found == listed


def test_the_keys_two_nodes_repeat_agree():
    steering = node_parameters("swerve_kinematics")
    health = node_parameters("mobility_health")
    for key in ("zero_command", "cmd_vel_stamped"):
        assert health[key] == steering[key], key
    assert health["cmd_vel_timeout"] == steering["command_timeout"]
    feedback = {node: node_parameters(node)["feedback_msg"] for node in tuned_files()}
    assert len(set(feedback.values())) == 1, feedback


def test_the_names_and_the_mux_load():
    names = yaml.safe_load(FILES.path("mobility/names.yaml").read_text(encoding="utf-8"))["names"]
    assert names and all(isinstance(v, str) for v in names.values())
    mux = yaml.safe_load(FILES.path("mobility/mux.yaml").read_text(encoding="utf-8"))
    assert "topics" in mux["twist_mux"]["ros__parameters"]


def test_each_extra_file_holds_the_block_of_its_node():
    for node, files in extra_files().items():
        for relative in files:
            assert parameters(relative, node)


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


def test_the_estop_timeout_has_one_file_and_no_node_file_repeats_it():
    assert blocks(constant("ESTOP_FILE")) == {"/**": {"ros__parameters": {"estop_timeout": 1.5}}}
    for path in (REPO / "configs/mobility").rglob("*.yaml"):
        if path.name == "estop_timeout.yaml":
            continue
        for node, block in yaml.safe_load(path.read_text(encoding="utf-8")).items():
            if isinstance(block, dict) and "ros__parameters" in block:
                assert "estop_timeout" not in block["ros__parameters"], (path.name, node)


def test_the_board_health_pair_has_one_file_and_the_wheel_board_copy_equals_it():
    pair = blocks("mobility/board_health.yaml")["/**"]["ros__parameters"]
    assert pair == {"require_health": True, "health_timeout": 2.0}
    wheels = REPO / "src/hardware/rover_actuators/config/wheels.yaml"
    copy = yaml.safe_load(wheels.read_text(encoding="utf-8"))["wheel_actuator"]["ros__parameters"]
    assert copy["health_timeout"] == pair["health_timeout"]
    real = blocks("mobility/targets/real_drive.yaml")
    for node in ("drive_actuator", "drive_sensor"):
        assert not set(pair) & set(real[node]["ros__parameters"]), node


def test_the_real_target_is_one_file_with_a_block_per_node():
    real = blocks("mobility/targets/real_drive.yaml")
    nodes = ["autotune", "drive_actuator", "drive_sensor", "wheel_controller", "wheel_odometry"]
    assert sorted(real) == nodes
    assert not (REPO / "src/hardware/rover_actuators/config/real_drive.yaml").exists()
    assert not (REPO / "src/hardware/rover_sensors/config/real_drive.yaml").exists()
    sensor = real["drive_sensor"]["ros__parameters"]
    actuator = real["drive_actuator"]["ros__parameters"]
    assert {"source_timeout", "feedback_max_wait", "steer_rate_window"} <= set(sensor)
    assert {"update_rate", "duty_depth", "estop_brake", "max_duty"} <= set(actuator)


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
