"""The ROS-TCP endpoint for Unity with Nagle's algorithm off.

The stock endpoint and Unity's connector both leave Nagle on. A small message written before the
previous one is acknowledged waits for that acknowledgement, and Linux delays them by up to 40 ms,
which made every exchange with Unity take about 38 ms. This runs the stock server and only sets,
on the Unity connection:

    TCP_NODELAY   small writes go out at once
    TCP_QUICKACK  re-armed after every read, so Unity's own Nagle does not wait either

ROS_IP and ROS_TCP_PORT are parameters, as in the stock launch.
"""

import socket

import rclpy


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


def main(args=None):
    # imported here: it is a third party package, not needed to import the rest of this one
    from ros_tcp_endpoint import TcpServer
    from ros_tcp_endpoint.client import ClientThread

    patch_client_thread(ClientThread)
    rclpy.init(args=args)
    server = TcpServer("UnityEndpoint")
    server.get_logger().info("Unity endpoint with TCP_NODELAY and TCP_QUICKACK")
    server.start()
    server.setup_executor()
    server.destroy_nodes()
    rclpy.shutdown()
