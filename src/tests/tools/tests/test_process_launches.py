"""The nodes that the launch files start are the ones configs/stack/processes.yaml lists, for the
rover, both simulators and the mock. The launch files are read with their arguments; nothing is
started."""

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext
from launch.actions import EmitEvent, ExecuteLocal, RegisterEventHandler, TimerAction
from launch.launch_description_sources import get_launch_description_from_any_launch_file
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import LoadComposableNodes, Node
from processes_fakes import REPO, load_processes

from stack.graph import Classifier, Snapshot
from stack.plan import Planner
from stack.processes import SIMULATORS

pytestmark = pytest.mark.unit

PROCESSES = load_processes().placed(lambda _: ("pi",))
TARGETS = ("", *SIMULATORS)
OWN_NAMES = {"parameter_bridge": "ros_gz_bridge"}  # programs whose node has another name
UNNAMED = "<node_name_unspecified>"  # what launch_ros says of a node without a name


class LaunchReader:
    """The names of the nodes that a launch file would start.

    Example:
        LaunchReader().nodes("rover_can_bus", "can.launch.py", ["buses:=can0"])
    """

    def __init__(self):
        self._context = LaunchContext()
        self._found = []

    def nodes(self, package, file, arguments) -> list:
        path = f"{get_package_share_directory(package)}/launch/{file}"
        for argument in arguments:
            name, _, value = argument.partition(":=")
            self._context.launch_configurations[name] = value
        self._context.extend_locals({"current_launch_file_path": path})
        for entity in get_launch_description_from_any_launch_file(path).entities:
            self._read(entity)
        return self._found

    def _read(self, entity):
        context = self._context
        condition = getattr(entity, "condition", None)
        if condition is not None and not condition.evaluate(context):
            return
        if isinstance(entity, LoadComposableNodes):
            for node in entity._LoadComposableNodes__composable_node_descriptions:
                self._found.append(perform_substitutions(context, node.node_name))
        elif isinstance(entity, Node):
            entity._perform_substitutions(context)
            name = entity.node_name.rsplit("/", 1)[-1]
            if name == UNNAMED:
                program = normalize_to_list_of_substitutions(entity.node_executable)
                name = perform_substitutions(context, program)
                name = OWN_NAMES.get(name, name)
            self._found.append(name)
        elif not isinstance(entity, ExecuteLocal | EmitEvent | RegisterEventHandler | TimerAction):
            for inner in entity.visit(context) or ():
                self._read(inner)


# nodes of the processes that no launch file names: Gazebo's plugin makes the first two, and the
# spawners load the controllers into it
INSIDE_GAZEBO = {
    "gz_ros_control",
    "controller_manager",
    "joint_state_broadcaster",
    "rocker_coupling_controller",
    "steer_pid_controller",
    "wheel_pid_controller",
}
# processes.yaml leaves these out: the container is can_container_1 and so on after a respawn,
# `create` puts the rover into Gazebo and ends, and a command mux comes with its board
UNLISTED = {"can_container", "create"}
MUX = "_command_mux"


def launches():
    """(process, target, launch) of everything that `rover up` can start."""
    for target in TARGETS:
        for name in PROCESSES.names:
            if name in PROCESSES.stand_ins() if target else PROCESSES.get(name).stands_in_for:
                continue  # on a simulator it is replaced; the simulator is no part of the rover
            for launch in PROCESSES.get(name).launches_for(target):
                yield pytest.param(
                    name, target, launch, id=f"{name}-{target or 'real'}-{launch.file}"
                )


@pytest.mark.parametrize(("name", "target", "launch"), launches())
def test_a_launch_starts_the_nodes_of_its_process_and_no_other(name, target, launch):
    try:
        get_package_share_directory(launch.package)
    except PackageNotFoundError:  # zed_wrapper, or a package that a narrowed CI run left out
        pytest.skip(f"{launch.package} is not built here")
    plan = Planner(PROCESSES, target, lambda _: False).plan(
        [name], Classifier(PROCESSES, target).all(Snapshot()), Snapshot()
    )
    (step,) = (s for s in plan.launchings if s.launch.file == launch.file)
    package, file, *arguments = step.words({"repo": REPO, "computer": "pi"})
    found = LaunchReader().nodes(package, file, arguments)
    assert sorted(n for n in found if n not in UNLISTED and not n.endswith(MUX)) == sorted(
        {*launch.nodes, *launch.also} - INSIDE_GAZEBO
    )
