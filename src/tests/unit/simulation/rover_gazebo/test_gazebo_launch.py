"""gazebo.launch.py starts the simulator and then the controllers in the order the suspension
needs. Read from the launch description, nothing is started."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument

pytestmark = pytest.mark.unit

PATH = Path(get_package_share_directory("rover_gazebo")) / "launch" / "gazebo.launch.py"
spec = importlib.util.spec_from_file_location("gazebo_launch", PATH)
gazebo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gazebo)


@pytest.fixture
def entities(monkeypatch):
    """The description with its nodes as records and each exit handler as (target, started)."""
    monkeypatch.setattr(gazebo, "Node", lambda **kw: SimpleNamespace(**kw))
    monkeypatch.setattr(gazebo, "RegisterEventHandler", lambda handler: handler)
    monkeypatch.setattr(
        gazebo, "OnProcessExit", lambda target_action, on_exit: (target_action, on_exit)
    )
    return gazebo.generate_launch_description().entities


def spawner(node):
    return node.arguments[0]


def test_the_arguments_are_those_of_the_simulator_and_the_spawn(entities):
    names = {e.name for e in entities if isinstance(e, DeclareLaunchArgument)}
    assert names == {"world", "physics_engine", "gui", "x", "y", "z", "yaw"}


def test_the_model_is_spawned_from_the_robot_description_topic(entities):
    (spawn,) = (e for e in entities if getattr(e, "executable", "") == "create")
    assert spawn.arguments[:4] == ["-topic", "robot_description", "-name", "rover"]


def test_the_controllers_start_one_after_the_other_as_the_suspension_needs(entities):
    (spawn,) = (e for e in entities if getattr(e, "executable", "") == "create")
    chain = [e for e in entities if isinstance(e, tuple)]
    (first, second, third) = chain
    assert first[0] is spawn
    assert [spawner(n) for n in first[1]] == ["joint_state_broadcaster"]
    assert first[1][0].arguments[-2:] == [
        "--controller-ros-args",
        "-r joint_states:=gz/joint_states",
    ]
    assert second[0] is first[1][0]
    coupling, holds = second[1]
    assert spawner(coupling) == "rocker_coupling_controller"
    words = ["".join(part.text for part in word) for word in holds.cmd]
    assert words[-2:] == ["/rocker_coupling_controller/holding", "std_msgs/msg/Bool"]
    # the drive controllers wait for the suspension to hold, the first message on `holding`
    assert third[0] is holds
    assert [spawner(n) for n in third[1]] == ["steer_pid_controller", "wheel_pid_controller"]
