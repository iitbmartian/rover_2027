"""Start the Gazebo drive adapter: ros2 launch rover_gazebo adapter.launch.py use_sim_time:=true

It turns the drive stack's wheel efforts into the simulator's joint commands and reads the wheels
back. The simulator itself and its controllers are started by gazebo.launch.py, this adapter by
rover_bringup joints.launch.py domain:=gazebo. The arguments are those of NodeSettings in
rover_node_kit; the settings are config/gazebo_drive.yaml.
"""

from rover_node_kit.launch.adapter_launch import AdapterLaunch


def generate_launch_description():
    """Entry point of ros2 launch."""
    adapter = AdapterLaunch(
        "rover_gazebo", "gazebo_adapter.py", "gazebo_adapter", "gazebo_drive.yaml"
    )
    return adapter.description()
