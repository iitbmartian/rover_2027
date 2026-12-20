"""Sends that never wait for the Wi-Fi, for the ROS node of the panel and of rover_up."""

import os
from contextlib import contextmanager

VARIABLE = "FASTRTPS_DEFAULT_PROFILES_FILE"


@contextmanager
def quick_network(repo):
    """The first node made inside uses configs/stack/laptop_network.xml, and so do all later ones of
    this program. The programs it starts do not. A file that the person set stays.

    Example:
        with quick_network(repo):
            node = rclpy.create_node("rover_up")
    """
    if VARIABLE in os.environ:
        yield
        return
    os.environ[VARIABLE] = str(repo / "configs" / "stack" / "laptop_network.xml")
    try:
        yield
    finally:
        del os.environ[VARIABLE]
