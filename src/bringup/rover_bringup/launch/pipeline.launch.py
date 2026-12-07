"""The whole simulated rover stack in one command: Gazebo, EKF, SLAM and Nav2.

    ros2 launch rover_bringup pipeline.launch.py
    ros2 launch rover_bringup pipeline.launch.py world:=marsyard.sdf rviz:=true
    ros2 launch rover_bringup pipeline.launch.py localization:=true
    ros2 launch rover_bringup pipeline.launch.py nav_rviz:=true

Exactly one node owns each transform in map -> odom -> base_footprint: RTAB-Map the first, and
the EKF under odom_source:=ekf (the default) the second, otherwise the odometry node that
rover_slam starts for the chosen odom_source.

Everything after the simulator starts on a timer, so Gazebo can load the world and bridge first.
Nav2 goes last, once /map and the transforms exist for its costmaps.
"""

import importlib.util
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap


def delays():
    """Start delays in s, from config/pipeline.yaml over the defaults here."""
    values = {"estimators_delay": 8.0, "nav2_delay": 15.0}
    share = get_package_share_directory("rover_bringup")
    with open(os.path.join(share, "config", "pipeline.yaml")) as f:
        values.update(yaml.safe_load(f) or {})
    return values["estimators_delay"], values["nav2_delay"]


ESTIMATORS_DELAY, NAV2_DELAY = delays()


def renamed(context):
    """{name in the code: name to use} of the drive stack, as mobility.launch.py reads them."""
    share = get_package_share_directory("rover_bringup")
    path = os.path.join(share, "launch", "mobility.launch.py")
    spec = importlib.util.spec_from_file_location("mobility_launch", path)
    mobility = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mobility)
    return dict(mobility.remappings(LaunchConfiguration("names").perform(context)))


def drive_stack_names(context):
    """Apply the renamed mobility/ topics to the estimators and navigation too.

    cmd_vel is not remapped here: inside Nav2 the same name is used before the smoother and the
    collision monitor. Navigation is given its output topic instead.
    """
    return [
        SetRemap(src=old, dst=new)
        for old, new in renamed(context).items()
        if old.startswith("mobility/")
    ]


FLAG = ["true", "false", "True", "False", "1", "0"]
# name, default, choices, description
ARGUMENTS = [
    ("world", "empty_world.sdf", None, "empty_world, flat, ledge, bars or marsyard (.sdf)"),
    ("sim", "harmonic", ["harmonic", "fortress"], "plugin names"),
    ("gui", "true", None, "false runs Gazebo without a window"),
    ("teleop", "false", None, "keyboard teleop in this terminal"),
    ("teleop_gui", "false", None, "keyboard teleop window"),
    ("physics_engine", "", None, "gz sim --physics-engine, empty keeps DART"),
    ("mass_scale", "1.0", None, "scales every body mass"),
    ("mesh_collision", "false", None, "mesh collision on the chassis, rockers and knuckles"),
    ("x", "0.0", None, "spawn position"),
    ("y", "0.0", None, "spawn position"),
    ("z", "0.02", None, "spawn position"),
    ("yaw", "0.0", None, "spawn heading"),
    ("publish_odom", "false", FLAG, "wheel odometry, the dashboard's speed"),
    ("use_imu", "true", FLAG, "also fuse the IMU into the filter"),
    ("use_gps", "false", FLAG, "fuse GPS, needs a NavSatFix source"),
    ("noisy_wheels", "false", FLAG, "inject test noise into the wheel measurements"),
    ("odom_source", "ekf", ["ekf", "visual", "lidar", "ground_truth"], "owner of odom"),
    ("localization", "false", ["true", "false"], "localise against database_path"),
    ("database_path", "~/.ros/rover_slam.db", None, "RTAB-Map database"),
    ("delete_db_on_start", "true", ["true", "false"], "start with an empty map"),
    ("viz", "true", ["true", "false"], "rtabmap_viz"),
    ("rviz", "false", ["true", "false"], "RViz with the SLAM layout"),
    ("dense_map", "false", ["true", "false"], "assemble a dense cloud map"),
    ("names", "", None, "a file renaming some topics of config/names.yaml"),
    ("nav_rviz", "false", ["true", "false"], "RViz with the Nav2 goal tool"),
]


def included(package, launch_file, names=(), **given):
    """Include a launch file, passing the named arguments through and the given values.

    The group is scoped: an include does not scope launch arguments by itself, so Nav2's
    sim:=true would overwrite the pipeline's sim:=harmonic.
    """
    share = get_package_share_directory(package)
    arguments = {name: LaunchConfiguration(name) for name in names}
    arguments.update(given)
    source = PythonLaunchDescriptionSource(os.path.join(share, "launch", launch_file))
    include = IncludeLaunchDescription(source, launch_arguments=arguments.items())
    return GroupAction(scoped=True, actions=[include])


def navigation(context):
    """Navigation, and what has to hold while it drives."""

    def on(name):
        return LaunchConfiguration(name).perform(context).lower() in ("true", "1")

    # Nav2 asks for a body motion. In an explicit steering mode the same command would sweep the
    # wheels instead, so the mode is set when navigation starts.
    names = renamed(context)
    set_mode = ExecuteProcess(
        cmd=[
            "ros2",
            "topic",
            "pub",
            "--once",
            "--wait-matching-subscriptions",
            "1",  # swerve_kinematics
            "--qos-reliability",
            "reliable",
            "--qos-durability",
            "transient_local",
            names.get("mobility/steer_mode", "mobility/steer_mode"),
            "std_msgs/msg/String",
            "{data: ackermann}",
        ],  # fmt: skip
        output="screen",
    )
    navigate = included(
        "rover_nav2",
        "navigation.launch.py",
        sim="true",
        use_sim_time="true",
        cmd_vel_topic=names.get("cmd_vel", "cmd_vel"),
        # navigation keeps to the simulator's top speeds, like the drive stack and the teleop
        limits_override=os.path.join(
            get_package_share_directory("rover_actuators"), "config", "gazebo_mobility.yaml"
        ),
    )
    actions = [navigate, set_mode]
    if on("teleop") or on("teleop_gui"):
        warning = (
            "WARNING: teleop and navigation both publish cmd_vel, and teleop is not checked "
            "by the collision monitor"
        )
        actions.insert(0, LogInfo(msg=warning))
    return [TimerAction(period=NAV2_DELAY, actions=actions)]


def generate_launch_description():
    sim = included(
        "rover_bringup",
        "sim.launch.py",
        [
            "world",
            "sim",
            "gui",
            "teleop",
            "teleop_gui",
            "physics_engine",
            "mass_scale",
            "mesh_collision",
            "x",
            "y",
            "z",
            "yaw",
            "names",
            "publish_odom",
        ],  # fmt: skip
    )
    owns_odom = PythonExpression(
        ["'true' if '", LaunchConfiguration("odom_source"), "' == 'ekf' else 'false'"]
    )
    ekf = included(
        "rover_ekf",
        "ekf.launch.py",
        ["use_imu", "use_gps", "noisy_wheels"],
        publish_tf=owns_odom,
        use_sim_time="true",
    )
    slam = included(
        "rover_slam",
        "slam.launch.py",
        [
            "odom_source",
            "localization",
            "database_path",
            "delete_db_on_start",
            "viz",
            "rviz",
            "dense_map",
        ],  # fmt: skip
        use_sim_time="true",
    )

    # Near field obstacle cloud for the local costmap, from the depth image: Gazebo stamps its
    # own point cloud with a frame whose axes it does not use, which draws a wall beside the rover.
    nav2_share = get_package_share_directory("rover_nav2")
    depth_cloud = Node(
        package="rtabmap_util",
        executable="point_cloud_xyz",
        name="depth_cloud",
        output="screen",
        parameters=[os.path.join(nav2_share, "config", "depth_cloud.yaml"), {"use_sim_time": True}],
        remappings=[
            ("depth/image", "/camera/depth_image"),
            ("depth/camera_info", "/camera/camera_info"),
            ("cloud", "/camera/depth_points"),
        ],
    )
    nav_rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", os.path.join(nav2_share, "rviz", "nav2_sim.rviz")],
        condition=IfCondition(LaunchConfiguration("nav_rviz")),
    )

    arguments = [
        DeclareLaunchArgument(name, default_value=default, choices=choices, description=text)
        for name, default, choices, text in ARGUMENTS
    ]
    return LaunchDescription(
        [
            *arguments,
            OpaqueFunction(function=drive_stack_names),
            sim,
            TimerAction(period=ESTIMATORS_DELAY, actions=[ekf, slam, depth_cloud]),
            nav_rviz,
            OpaqueFunction(function=navigation),
        ]
    )
