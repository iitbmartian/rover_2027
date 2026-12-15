"""The endpoint patch sets the socket options of every Unity connection, and the launch refuses a
taken port."""

import socket

import pytest
from launch import LaunchContext
from rover_unity import endpoint

pytestmark = pytest.mark.unit


class Conn:
    def __init__(self):
        self.options = []

    def setsockopt(self, level, name, value):
        self.options.append((name, value))


class FakeClientThread:
    """The two methods of the stock ClientThread that the patch wraps."""

    def __init__(self, conn):
        self.conn = conn

    @staticmethod
    def recvall(conn, size, flags=0):
        return b"x" * size


def test_every_connection_gets_nodelay_and_quickack_after_each_read():
    endpoint.patch_client_thread(FakeClientThread)
    conn = Conn()
    thread = FakeClientThread(conn)
    assert (socket.TCP_NODELAY, 1) in conn.options and thread.conn is conn
    assert FakeClientThread.recvall(conn, 3) == b"xxx"
    if hasattr(socket, "TCP_QUICKACK"):
        assert (socket.TCP_QUICKACK, 1) in conn.options


def test_the_launch_refuses_a_port_that_is_taken():
    import importlib.util
    from pathlib import Path

    from ament_index_python.packages import get_package_share_directory

    path = Path(get_package_share_directory("rover_unity")) / "launch" / "endpoint.launch.py"
    spec = importlib.util.spec_from_file_location("endpoint_launch", path)
    launch_file = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_file)
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen()
        context = LaunchContext()
        context.launch_configurations.update(ros_ip="127.0.0.1", port=str(server.getsockname()[1]))
        with pytest.raises(RuntimeError, match="is taken"):
            launch_file.setup(context)
        context.launch_configurations["port"] = "1"  # nothing listens there
    assert len(launch_file.setup(context)) == 1


class FakeSubscriber:
    """The constructor of the stock RosSubscriber, which makes one volatile subscription."""

    def __init__(self, topic, message_class, tcp_server, queue_size=10):
        self.topic, self.made = topic, []
        self.made.append(("volatile", None))

    def create_subscription(self, message_class, topic, callback, qos, **kwargs):
        self.made.append(("latched", qos.durability))
        return object()

    def send(self, data):
        pass


def test_the_brake_and_the_steer_mode_are_also_heard_latched_and_other_topics_are_not():
    from rclpy.qos import QoSDurabilityPolicy

    endpoint.patch_subscriber(FakeSubscriber)
    latched = [("volatile", None), ("latched", QoSDurabilityPolicy.TRANSIENT_LOCAL)]
    assert FakeSubscriber("/safety/brake", object, None).made == latched
    # Unity started in twist mode after the last mode change still learns the mode in use
    assert FakeSubscriber("/mobility/steer_mode", object, None).made == latched
    # and which rover to show, sent once when the adapter starts
    assert FakeSubscriber("/unity/rover_model", object, None).made == latched
    assert FakeSubscriber("/mobility/setpoints", object, None).made == [("volatile", None)]
