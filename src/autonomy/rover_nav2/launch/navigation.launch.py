"""Nav2 for the rover: planning, control, recovery and lifecycle management.

Localisation is not started here: SLAM publishes /map and the map->odom transform.

    ros2 launch rover_nav2 navigation.launch.py              # real rover (nav2_params.yaml)
    ros2 launch rover_nav2 navigation.launch.py sim:=true    # Gazebo

The node list and the cmd_vel remap chain follow nav2_bringup's navigation_launch.py.
It is not included, since nav2_bringup depends on Gazebo, RViz and slam_toolbox.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from rover_nav2.rover_values import capped_file, rewrites


def servers(context):
    """The Nav2 nodes, once the parameter file and the target's limits are known."""
    pkg_share = get_package_share_directory("rover_nav2")

    namespace = LaunchConfiguration("namespace").perform(context)
    if namespace:
        # the nodes and many topics of the parameter files are not namespaced: Nav2 would start
        # with none of its settings
        raise RuntimeError(f"namespace:={namespace} is not supported, leave it empty")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")

    override = LaunchConfiguration("limits_override").perform(context)
    source = capped_file(params_file.perform(context), override)

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=source,
            root_key="",
            param_rewrites={
                "autostart": autostart,
                "cmd_vel_out_topic": LaunchConfiguration("cmd_vel_topic"),
                **rewrites(override),
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    # Raw velocity, before the smoother and the collision monitor. The smoother
    # publishes cmd_vel_smoothed, which the collision monitor reads.
    raw_velocity = remappings + [("cmd_vel", "cmd_vel_raw")]

    def server(package, executable, remaps=remappings, **kwargs):
        return Node(
            package=package,
            executable=executable,
            output="screen",
            parameters=[configured_params, {"use_sim_time": use_sim_time}],
            remappings=remaps,
            **kwargs,
        )

    # docking_server is left out: nothing on this rover docks, and opennav_docking
    # 1.3.x can segfault while configuring, which leaves every other node inactive.
    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "route_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "bt_navigator",
        "waypoint_follower",
    ]

    return [
        # cancels every goal on e-stop
        Node(
            package="rover_nav2",
            executable="goal_cancel",
            name="goal_cancel",
            output="screen",
            parameters=[
                os.path.join(pkg_share, "config", "goal_cancel.yaml"),
                {"use_sim_time": use_sim_time, "zero_topic": LaunchConfiguration("cmd_vel_topic")},
            ],
        ),
        server("nav2_controller", "controller_server", raw_velocity),
        server("nav2_smoother", "smoother_server", name="smoother_server"),
        server("nav2_planner", "planner_server", name="planner_server"),
        server("nav2_route", "route_server", name="route_server"),
        server("nav2_behaviors", "behavior_server", raw_velocity, name="behavior_server"),
        server("nav2_bt_navigator", "bt_navigator", name="bt_navigator"),
        server("nav2_waypoint_follower", "waypoint_follower", name="waypoint_follower"),
        server(
            "nav2_velocity_smoother",
            "velocity_smoother",
            raw_velocity,
            name="velocity_smoother",
        ),
        server("nav2_collision_monitor", "collision_monitor", name="collision_monitor"),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "node_names": lifecycle_nodes,
                }
            ],
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("rover_nav2")
    sim = LaunchConfiguration("sim")
    default_params_file = PathJoinSubstitution(
        [
            pkg_share,
            "config",
            PythonExpression(
                [
                    "'nav2_params_sim.yaml' if '",
                    sim,
                    "'.lower() in ('true', '1') else 'nav2_params.yaml'",
                ]
            ),
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Not supported, anything but empty is refused",
            ),
            DeclareLaunchArgument(
                "sim",
                default_value="false",
                description="Run against a simulator: selects the sim parameter file "
                "and the simulated clock",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value=sim,
                description="Use /clock instead of wall time. Follows sim unless set",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="Nav2 parameter file. Overrides the sim or real choice",
            ),
            DeclareLaunchArgument(
                "limits_override",
                default_value="",
                description="A target's settings file: its lower limits cap the speeds too",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="cmd_vel_nav",
                description="Where the collision monitor sends the velocity commands",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Have the lifecycle manager activate the nodes at start",
            ),
            OpaqueFunction(function=servers),
        ]
    )
