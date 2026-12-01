"""RTAB-Map SLAM. It needs the sensor topics of a running rover or simulator.

ros2 launch rover_slam slam.launch.py odom_source:=lidar rviz:=true use_sim_time:=true  # simulator

The nodes run without a namespace, so the grid is on /map, where Nav2 looks for it.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REMAPPINGS = [
    ("rgb/image", "camera/image_raw"),
    ("rgb/camera_info", "camera/camera_info"),
    ("depth/image", "camera/depth_image"),
    ("scan_cloud", "lidar/points"),
    ("imu", "imu/data"),
    # the odometry nodes would otherwise publish on odom, which is the simulator's ground truth
    ("odom", "rtabmap/odom"),
]


def node(package, executable, parameters, **kwargs):
    kwargs.setdefault("remappings", REMAPPINGS)
    return Node(
        package=package, executable=executable, output="screen", parameters=parameters, **kwargs
    )


def rover_box():
    """The mapper's Grid/Footprint* settings, from rover_description."""
    share = get_package_share_directory("rover_description")
    with open(os.path.join(share, "config", "rover_footprint.yaml")) as f:
        box = yaml.safe_load(f)["mapping_box"]
    return {f"Grid/Footprint{k.title()}": str(float(box[k])) for k in ("length", "width", "height")}


def odometry_nodes(source, params, sim_time):
    """The node that publishes odom -> base_footprint. With ekf it is started elsewhere."""
    if source == "ground_truth":
        # a simulation package: not a dependency of this one, bringup depends on both
        return [node("rover_gazebo", "gt_odom_tf.py", [sim_time], name="gt_odom_tf", remappings=[])]
    executable = {"visual": "rgbd_odometry", "lidar": "icp_odometry"}.get(source)
    if executable is None:
        return []
    quiet = ["--ros-args", "--log-level", "warn"]
    return [node("rtabmap_odom", executable, params(executable), arguments=quiet)]


def launch_setup(context):
    # plain Python rather than conditions: an unused database flag must not leave an empty argument
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory("rover_slam")
    with open(os.path.join(share, "config", "rtabmap.yaml")) as f:
        config = yaml.safe_load(f)
    config["rtabmap"]["ros__parameters"].update(rover_box())
    sim_time = {"use_sim_time": arg("use_sim_time") == "true"}

    def params(*blocks, **extra):
        merged = {}
        for block in blocks:
            merged.update(config[block]["ros__parameters"])
        return [{**merged, **sim_time, **extra}]

    odom_source = arg("odom_source")
    nodes = [node("rtabmap_sync", "rgbd_sync", params("rgbd_sync"))]
    nodes += odometry_nodes(odom_source, params, sim_time)

    # visual and lidar publish rtabmap/odom. For the other two, naming the odometry frame makes the
    # mapper and the viewer read TF instead
    from_tf = ["odom_from_tf"] if odom_source in ("ground_truth", "ekf") else []
    mapper = ["rtabmap", *from_tf]
    if odom_source == "ekf":
        mapper.append("odom_from_ekf")
    database = {"database_path": os.path.expanduser(arg("database_path"))}
    flags = []
    if arg("localization") == "true":
        mapper.append("rtabmap_localization")
    elif arg("delete_db_on_start") == "true":
        flags = ["-d"]
    nodes.append(node("rtabmap_slam", "rtabmap", params(*mapper, **database), arguments=flags))

    if arg("viz") == "true":
        nodes.append(node("rtabmap_viz", "rtabmap_viz", params("rtabmap_viz", *from_tf)))

    if arg("dense_map") == "true":
        # its own namespace, or its cloud_map would collide with the mapper's
        nodes.append(
            node(
                "rtabmap_util",
                "map_assembler",
                params("map_assembler"),
                namespace="dense_map",
                remappings=[("mapData", "/mapData")],  # the mapper's, outside the namespace
            )
        )

    if arg("rviz") == "true":
        layout = os.path.join(share, "rviz", "rover_slam.rviz")
        nodes.append(node("rviz2", "rviz2", [sim_time], arguments=["-d", layout], remappings=[]))

    return nodes


def flag(name, default, description):
    return DeclareLaunchArgument(
        name, default_value=default, choices=["true", "false"], description=description
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "odom_source",
                default_value="ground_truth",
                choices=["visual", "lidar", "ground_truth", "ekf"],
                description="source of odom -> base_footprint: ground_truth republishes the "
                "simulator's odom; ekf starts no odometry node and needs rover_ekf's filter "
                "running; lidar runs icp_odometry, which needs obstacles around; visual runs "
                "rgbd_odometry, which needs a textured scene (marsyard.sdf)",
            ),
            flag("localization", "false", "localise in an existing database instead of mapping"),
            DeclareLaunchArgument(
                "database_path",
                default_value="~/.ros/rover_slam.db",
                description="RTAB-Map database file",
            ),
            flag("delete_db_on_start", "true", "when mapping, erase the database at start"),
            flag("dense_map", "false", "publish a 3D cloud on /dense_map/cloud_map for RViz"),
            flag("viz", "true", "start rtabmap_viz"),
            flag("rviz", "false", "start RViz with the map, clouds and TF"),
            flag("use_sim_time", "false", "take the time from /clock, true in a simulator"),
            OpaqueFunction(function=launch_setup),
        ]
    )
