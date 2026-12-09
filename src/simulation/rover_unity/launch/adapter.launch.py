"""Start the Unity drive adapter: ros2 launch rover_unity adapter.launch.py

It joins the drive stack to the Unity simulation over the ROS-TCP endpoint, which
endpoint.launch.py starts. The arguments are those of NodeSettings in rover_node_kit; the settings
are config/drive/adapter.yaml, and the files of config/links/ go in late_params.
"""

from rover_node_kit.launch.adapter_launch import AdapterLaunch


def generate_launch_description():
    """Entry point of ros2 launch."""
    adapter = AdapterLaunch(
        "rover_unity", "unity_adapter.py", "unity_adapter", "drive/adapter.yaml"
    )
    return adapter.description()
