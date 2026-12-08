"""The CAN driver and the sensor and actuator node of every board, in one component container, and
beside it the CAN manager in a process of its own."""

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
from rover_node_kit.launch.settings_files import SettingsFiles

RESPAWN_DELAY = 2.0  # s

# (package, plugin, executable, node name, parameter file argument). The driver is last, so that the
# board nodes are listening before it reads the first frame.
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
    # the driver, last
    ("rover_can", "rover_can::CanBusNode", "can_bus", "can_bus", "can_params"),
)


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


def parameters_of(context, name, argument):
    # the names first, so that a node's own file may still set one
    files = ["topics", argument]
    for side in ("actuator", "sensor"):
        if name.endswith(f"_{side}"):
            files.append(f"{side}_directions")
    parameters = [LaunchConfiguration(a).perform(context) for a in files]
    channel = LaunchConfiguration("channel").perform(context)
    values = {}
    if name in ("can_bus", "can_manager") and channel:
        values["channel"] = channel
    boards = LaunchConfiguration("boards").perform(context)
    names = [board.strip() for board in boards.split(",") if board.strip()]
    if name == "can_bus" and names:
        values["start_boards"] = names
    if values:
        parameters.append(override(name, values))
    return parameters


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
    """can_manager of rover_can, always a process of its own: it has to notice the driver dying."""
    if not flag(context, "manager"):
        return []
    # left out, with a line saying so, in a build of rover_can that does not have it
    if not (Path(get_package_prefix("rover_can")) / "lib" / "rover_can" / "can_manager").is_file():
        return [LogInfo(msg="can_manager is not built in rover_can, starting without it")]
    return [
        Node(
            package="rover_can",
            executable="can_manager",
            name="can_manager",
            parameters=parameters_of(context, "can_manager", "manager_params"),
            output="screen",
            respawn=respawn,
            respawn_delay=RESPAWN_DELAY,
        )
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
    return manager(context, respawn) + [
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


def config(package, name):
    return str(Path(get_package_share_directory(package)) / "config" / name)


def generate_launch_description():
    arguments = [
        ("channel", "", "CAN interface, empty: the one in the driver's parameter file"),
        ("composed", "true", "in one component container, false: a process for each node"),
        ("respawn", "true", "restart a process when it dies"),
        ("boards", "", "boards running from the start, e.g. fr,fl, empty: as in can_params"),
        (
            "manager",
            "true",
            "start can_manager, without it nothing reports a silent or wrong board",
        ),
        ("topics", config("rover_can", "can_topics.yaml"), "names of the CAN topics and services"),
        ("can_params", config("rover_can", "can_bus.yaml"), "parameter file of the driver"),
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
            config("rover_can", "can_manager.yaml"),
            "parameter file of can_manager",
        ),
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=value, description=text)
            for name, value, text in arguments
        ]
        + [OpaqueFunction(function=start)]
    )
