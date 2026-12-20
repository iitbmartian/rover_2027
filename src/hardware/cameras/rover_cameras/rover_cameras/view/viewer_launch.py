"""How camera_viewer starts. cameras.launch.py (gui:=true) and camera_viewer.launch.py both use it,
so the window is the same node with the same settings either way."""

from launch_ros.actions import Node
from rover_configs import ConfigFiles


class ViewerLaunch:
    """The camera_viewer action and the reading of the gui argument."""

    @staticmethod
    def wanted(text):
        """True for gui:=true, False for gui:=false, a RuntimeError for anything else."""
        if text not in ("true", "false"):
            raise RuntimeError(f"gui:={text}: give true or false")
        return text == "true"

    @staticmethod
    def node(settings):
        """settings: the NodeSettings of the launch. Not respawned: a window the operator closed
        stays closed."""
        own = str(ConfigFiles().path("cameras/cameras.yaml"))
        return Node(
            package="rover_cameras",
            executable="camera_viewer",
            name="camera_viewer",
            parameters=settings.parameters([own]),
            remappings=list(settings.renames),
            output="screen",
        )
