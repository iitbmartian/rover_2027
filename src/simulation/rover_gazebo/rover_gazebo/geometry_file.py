"""Where the geometry file of the model is."""

import os

from ament_index_python.packages import get_package_share_directory


def default_path():
    share = get_package_share_directory("rover_description")
    return os.path.join(share, "config", "rover_kinematics.yaml")
