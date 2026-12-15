"""The ROS-TCP endpoint for Unity with Nagle's algorithm off.

The stock endpoint and Unity's connector both leave Nagle on. A small message written before the
previous one is acknowledged waits for that acknowledgement, and Linux delays them by up to 40 ms,
which made every exchange with Unity take about 38 ms. This runs the stock server and only sets,
on the Unity connection:

    TCP_NODELAY   small writes go out at once
    TCP_QUICKACK  re-armed after every read, so Unity's own Nagle does not wait either

The brake, steer mode and rover model topics are also subscribed latched (patch_subscriber).

ROS_IP and ROS_TCP_PORT are parameters, as in the stock launch.
"""

import socket

import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.node.topic_names import BRAKE, STEER_MODE

ROVER_MODEL = "unity/rover_model"  # which rover Unity shows, from unity_adapter


def patch_client_thread(client_thread):
    """Set the two socket options on every Unity connection of ClientThread."""
    quickack = getattr(socket, "TCP_QUICKACK", None)
    init, recvall = client_thread.__init__, client_thread.recvall

    def patched_init(self, conn, *args, **kwargs):
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        init(self, conn, *args, **kwargs)

    def patched_recvall(conn, size, flags=0):
        data = recvall(conn, size, flags)
        if quickack is not None:  # Linux only
            try:
                conn.setsockopt(socket.IPPROTO_TCP, quickack, 1)
            except OSError:
                pass
        return data

    client_thread.__init__ = patched_init
    client_thread.recvall = staticmethod(patched_recvall)


def patch_subscriber(subscriber, latched_topics=(BRAKE, STEER_MODE, ROVER_MODEL)):
    """Also hear the latched value of these topics, as subscribe_brake does for the Python nodes.

    Unity's connector cannot choose a QoS, and the stock subscriber is volatile only, so a stop sent
    before Unity started Play would be missed, and so would the steering mode in use, which twist
    mode needs at once. The extra subscription is latched and quiet: a
    publisher that is not latched cannot feed it, which is expected.
    """
    init = subscriber.__init__

    def patched_init(self, topic, message_class, tcp_server, *args, **kwargs):
        init(self, topic, message_class, tcp_server, *args, **kwargs)
        if topic.lstrip("/") in {t.lstrip("/") for t in latched_topics}:
            quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
            self.latched_subscription = self.create_subscription(
                message_class, topic, self.send, LATCHED, event_callbacks=quiet
            )

    subscriber.__init__ = patched_init


def main(args=None):
    # imported here: it is a third party package, not needed to import the rest of this one
    from ros_tcp_endpoint import TcpServer
    from ros_tcp_endpoint.client import ClientThread
    from ros_tcp_endpoint.subscriber import RosSubscriber

    patch_client_thread(ClientThread)
    patch_subscriber(RosSubscriber)
    rclpy.init(args=args)
    server = TcpServer("UnityEndpoint")
    server.get_logger().info("Unity endpoint with TCP_NODELAY and TCP_QUICKACK")
    server.start()
    server.setup_executor()
    server.destroy_nodes()
    rclpy.shutdown()
