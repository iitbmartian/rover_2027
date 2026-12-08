"""The CAN driver of one bus alone, in a component container or as its own process. The bus, its
boards and their classes come from configs/ (rover_configs), after the driver's settings file."""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from rover_configs import LaunchFiles

RESPAWN_DELAY = 2.0  # s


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


def container(name_of_driver, parameters, respawn, restarts):
    """The component container with the driver, and what starts the next one when it dies."""
    # A new name after each death: the dead container's services stay listed for a while, and a
    # load request sent to them is never answered.
    name = f"can_container_{restarts}" if restarts else "can_container"
    # Components that read or send frames go in this list, with the same extra_arguments.
    components = [
        ComposableNode(
            package="rover_can",
            plugin="rover_can::CanBusNode",
            name=name_of_driver,
            parameters=parameters,
            extra_arguments=[{"use_intra_process_comms": True}],
        )
    ]
    process = ComposableNodeContainer(
        package="rclcpp_components",
        executable="component_container",
        name=name,
        namespace="",
        composable_node_descriptions=components,
        output="screen",
    )
    if not respawn:
        return [process]

    def restart(event, context):
        if context.is_shutdown:
            return []
        again = OpaqueFunction(
            function=lambda _: container(name_of_driver, parameters, respawn, restarts + 1)
        )
        return [TimerAction(period=RESPAWN_DELAY, actions=[again])]

    return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=restart)), process]


def start(context):
    files = LaunchFiles()
    name = LaunchConfiguration("bus").perform(context)
    bus = files.buses([name])[0] if name else files.buses()[0]
    settings = LaunchConfiguration("params").perform(context)
    parameters = [LaunchConfiguration("topics").perform(context), *files.driver(bus, settings)]
    channel = LaunchConfiguration("channel").perform(context)
    if channel:
        parameters.append(override(bus.driver, {"channel": channel}))
    respawn = flag(context, "respawn")

    if flag(context, "composed"):
        return container(bus.driver, parameters, respawn, 0)
    return [
        Node(
            package="rover_can",
            executable="can_bus",
            name=bus.driver,
            parameters=parameters,
            output="screen",
            respawn=respawn,
            respawn_delay=RESPAWN_DELAY,
        )
    ]


def generate_launch_description():
    config = Path(get_package_share_directory("rover_can")) / "config"
    configs = Path(get_package_share_directory("rover_configs")) / "can"
    arguments = [
        ("topics", str(config / "can_topics.yaml"), "names of the CAN topics and services"),
        ("bus", "", "bus of configs/can/buses.yaml, empty: the first"),
        ("params", str(configs / "driver.yaml"), "settings file of the driver"),
        ("channel", "", "CAN interface, empty: the one in configs/can/buses.yaml"),
        ("composed", "true", "in a component container, false: the can_bus executable"),
        ("respawn", "true", "restart the process when it dies"),
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=value, description=text)
            for name, value, text in arguments
        ]
        + [OpaqueFunction(function=start)]
    )
