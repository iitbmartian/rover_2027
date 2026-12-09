"""The CAN driver of every bus and the sensor and actuator node of every board, in one component
container, and beside it the CAN manager of every bus in a process of its own.

The buses, boards and frame layouts come from configs/ (rover_configs): each node gets its own
settings file, then its file of share/rover_configs/ros."""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from rover_configs import LaunchFiles
from rover_configs.wheel_boards.parameter_composer import ParameterComposer
from rover_node_kit.launch.settings_files import SettingsFiles

RESPAWN_DELAY = 2.0  # s

# (package, plugin, executable, node name, parameter file argument). The drivers come after these,
# so that the board nodes are listening before a driver reads the first frame.
NODES = (
    # wheel boards
    (
        "rover_sensors",
        "rover_sensors::WheelSensorNode",
        "wheel_sensor_node",
        "wheel_sensor",
        "wheel_sensor_params",
    ),
    (
        "rover_actuators",
        "rover_actuators::WheelActuatorNode",
        "wheel_actuator_node",
        "wheel_actuator",
        "wheel_params",
    ),
    # wrist
    (
        "rover_sensors",
        "rover_sensors::WristSensorNode",
        "wrist_sensor_node",
        "wrist_sensor",
        "arm_sensor_params",
    ),
    (
        "rover_actuators",
        "rover_actuators::WristActuatorNode",
        "wrist_actuator_node",
        "wrist_actuator",
        "arm_params",
    ),
    # link base
    (
        "rover_sensors",
        "rover_sensors::BaseSensorNode",
        "base_sensor_node",
        "base_sensor",
        "arm_sensor_params",
    ),
    (
        "rover_actuators",
        "rover_actuators::BaseActuatorNode",
        "base_actuator_node",
        "base_actuator",
        "arm_params",
    ),
    # gripper
    (
        "rover_sensors",
        "rover_sensors::GripperSensorNode",
        "gripper_sensor_node",
        "gripper_sensor",
        "arm_sensor_params",
    ),
    (
        "rover_actuators",
        "rover_actuators::GripperActuatorNode",
        "gripper_actuator_node",
        "gripper_actuator",
        "arm_params",
    ),
    # ODrives
    (
        "rover_sensors",
        "rover_sensors::OdriveSensorNode",
        "odrive_sensor_node",
        "odrive_sensor",
        "arm_sensor_params",
    ),
    (
        "rover_actuators",
        "rover_actuators::OdriveActuatorNode",
        "odrive_actuator_node",
        "odrive_actuator",
        "arm_params",
    ),
)
DRIVER = ("rover_can", "rover_can::CanBusNode", "can_bus")


def flag(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise RuntimeError(f"{name} must be true or false, got '{value}'")
    return value == "true"


def override(name, values):
    """A parameter file with what launch arguments set. Only a block with the node's name beats
    the settings file's block of that name: a plain dictionary would not, for a separate process."""
    with tempfile.NamedTemporaryFile("w", prefix="can_", suffix=".yaml", delete=False) as f:
        yaml.safe_dump({name: {"ros__parameters": values}}, f)
    return f.name


def listed(context, argument):
    text = LaunchConfiguration(argument).perform(context)
    return [word.strip() for word in text.split(",") if word.strip()]


def buses(context):
    """The buses to start, each with its driver and manager names."""
    files = LaunchFiles()
    found = files.buses(listed(context, "buses"))
    boards = set(listed(context, "boards"))
    if boards:  # a bus none of whose boards is named stays down: start_boards cannot be empty
        found = [b for b in found if boards & {n.name for n in files.nodes_on(b.name)}]
    return found


def parameters_of(context, name, argument):
    """A board node: the names first, so that a node's own file may still set one, then its own
    file and directions, then its file of configs/."""
    files = ["topics", argument]
    for side in ("actuator", "sensor"):
        if name.endswith(f"_{side}"):
            files.append(f"{side}_directions")
    parameters = [LaunchConfiguration(a).perform(context) for a in files]
    parameters.append(LaunchFiles().node(name))
    if name == "wheel_sensor":  # a board flashed with other values than configs/ is not ready
        composed = ParameterComposer.installed().for_node(name)
        parameters.append(override(name, {"config_hash": composed["config_hash"]}))
    return parameters


def bus_parameters(context, bus, side):
    """The driver (side can_params) or manager (manager_params) of one bus."""
    settings = LaunchConfiguration(side).perform(context)
    topics = LaunchConfiguration("topics").perform(context)
    files = LaunchFiles()
    is_driver = side == "can_params"
    name = bus.driver if is_driver else bus.manager
    own = files.driver(bus, settings) if is_driver else files.manager(bus, settings)
    values = {}
    channel = LaunchConfiguration("channel").perform(context)
    if channel:
        values["channel"] = channel
    on_bus = {n.name for n in files.nodes_on(bus.name)}
    start_boards = [b for b in listed(context, "boards") if b in on_bus]
    if is_driver and start_boards:
        values["start_boards"] = start_boards
    return [topics, *own, *([override(name, values)] if values else [])]


def container(respawn, restarts):
    """The component container with every node, and what starts the next one when it dies."""

    def build(context):
        # A new name after each death: the dead container's services stay listed for a while, and a
        # load request sent to them is never answered.
        components = [
            ComposableNode(
                package=package,
                plugin=plugin,
                name=name,
                parameters=parameters_of(context, name, argument),
                extra_arguments=[{"use_intra_process_comms": True}],
            )
            for package, plugin, _, name, argument in NODES
        ] + [
            ComposableNode(
                package=DRIVER[0],
                plugin=DRIVER[1],
                name=bus.driver,
                parameters=bus_parameters(context, bus, "can_params"),
                extra_arguments=[{"use_intra_process_comms": True}],
            )
            for bus in buses(context)
        ]
        process = ComposableNodeContainer(
            package="rclcpp_components",
            executable="component_container",
            name=f"can_container_{restarts}" if restarts else "can_container",
            namespace="",
            composable_node_descriptions=components,
            output="screen",
        )
        if not respawn:
            return [process]

        def restart(event, context):
            if context.is_shutdown:
                return []
            again = container(respawn, restarts + 1)
            return [TimerAction(period=RESPAWN_DELAY, actions=[again])]

        return [
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=restart)),
            process,
        ]

    return OpaqueFunction(function=build)


def manager(context, respawn):
    """can_manager of rover_can for every bus, each a process of its own: it has to notice the
    driver dying."""
    if not flag(context, "manager"):
        return []
    # left out, with a line saying so, in a build of rover_can that does not have it
    if not (Path(get_package_prefix("rover_can")) / "lib" / "rover_can" / "can_manager").is_file():
        return [LogInfo(msg="can_manager is not built in rover_can, starting without it")]
    return [
        Node(
            package="rover_can",
            executable="can_manager",
            name=bus.manager,
            parameters=bus_parameters(context, bus, "manager_params"),
            output="screen",
            respawn=respawn,
            respawn_delay=RESPAWN_DELAY,
        )
        for bus in buses(context)
    ]


# the launch arguments that name a parameter file
FILES = (
    "topics",
    "can_params",
    "wheel_params",
    "wheel_sensor_params",
    "arm_params",
    "arm_sensor_params",
    "actuator_directions",
    "sensor_directions",
    "manager_params",
)
# directions argument -> its package, whose shipped file lists every setting
DIRECTIONS = {"actuator_directions": "rover_actuators", "sensor_directions": "rover_sensors"}


def check_files(context):
    SettingsFiles.refuse_renamed_nodes(LaunchConfiguration(name).perform(context) for name in FILES)
    for argument, package in DIRECTIONS.items():
        path = LaunchConfiguration(argument).perform(context)
        SettingsFiles.refuse_unknown_settings(path, config(package, "directions.yaml"))


def start(context):
    check_files(context)
    respawn = flag(context, "respawn")
    if flag(context, "composed"):
        return [*manager(context, respawn), container(respawn, 0)]
    return (
        manager(context, respawn)
        + [
            Node(
                package=package,
                executable=executable,
                name=name,
                parameters=parameters_of(context, name, argument),
                output="screen",
                respawn=respawn,
                respawn_delay=RESPAWN_DELAY,
            )
            for package, _, executable, name, argument in NODES
        ]
        + [
            Node(
                package=DRIVER[0],
                executable=DRIVER[2],
                name=bus.driver,
                parameters=bus_parameters(context, bus, "can_params"),
                output="screen",
                respawn=respawn,
                respawn_delay=RESPAWN_DELAY,
            )
            for bus in buses(context)
        ]
    )


def config(package, name):
    return str(Path(get_package_share_directory(package)) / "config" / name)


def configs(name):
    return str(Path(get_package_share_directory("rover_configs")) / "can" / name)


def generate_launch_description():
    arguments = [
        ("buses", "", "buses to start, e.g. can0, empty: every bus with boards (configs/can)"),
        (
            "channel",
            "",
            "CAN interface of every bus started (tests: vcan0), empty: those of configs/can",
        ),
        ("composed", "true", "in one component container, false: a process for each node"),
        ("respawn", "true", "restart a process when it dies"),
        ("boards", "", "boards running from the start, e.g. fr,fl, empty: every board"),
        (
            "manager",
            "true",
            "start can_manager, without it nothing reports a silent or wrong board",
        ),
        ("topics", config("rover_can", "can_topics.yaml"), "names of the CAN topics and services"),
        ("can_params", configs("driver.yaml"), "settings of every driver"),
        ("wheel_params", config("rover_actuators", "wheels.yaml"), "wheel boards"),
        ("wheel_sensor_params", config("rover_sensors", "wheels.yaml"), "wheel boards, readings"),
        (
            "arm_params",
            config("rover_actuators", "arm.yaml"),
            "the arm: wrist, base, gripper, ODrives",
        ),
        ("arm_sensor_params", config("rover_sensors", "arm.yaml"), "the arm, readings"),
        (
            "actuator_directions",
            config("rover_actuators", "directions.yaml"),
            "which way every motor and the servo turns",
        ),
        (
            "sensor_directions",
            config("rover_sensors", "directions.yaml"),
            "which way every sensor counts, and the limit switches",
        ),
        (
            "manager_params",
            configs("manager.yaml"),
            "settings of every can_manager",
        ),
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=value, description=text)
            for name, value, text in arguments
        ]
        + [OpaqueFunction(function=start)]
    )
