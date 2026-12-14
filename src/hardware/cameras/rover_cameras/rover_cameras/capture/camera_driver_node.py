"""One per camera: read its RTSP stream and publish it as JPEG on cameras/<name>/compressed.

An unreachable or rebooting camera never stops the node: it retries and reports on diagnostics.
"""

import functools

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage

from rover_cameras.capture.pipeline import Stream, open_pipeline
from rover_cameras.capture.stream_keeper import StreamKeeper
from rover_cameras.capture.worker import CaptureWorker
from rover_cameras.jpeg import JpegCodec

SOURCE = "configs/cameras/cameras.yaml"
MAX_ABANDONED = 3  # stuck GStreamer threads left behind, see StreamKeeper


class CameraDriverNode(Node):
    def __init__(self, open_capture=open_pipeline, **node_kwargs):
        super().__init__("camera_driver", **node_kwargs)
        settings = RequiredSettings(self, SOURCE)
        self.camera = str(settings.read("camera_name"))
        own = f"cameras.{self.camera}."
        stream = Stream(
            address=str(settings.read(own + "address")),
            port=int(settings.read("port")),
            path=str(settings.read("path")),
            codec=str(settings.read(own + "codec")).lower(),
            hw_decode=bool(settings.read("hw_decode")),
            latency_ms=int(settings.read("latency_ms")),
        )
        fps = float(settings.read(own + "fps"))
        self.quality = int(settings.read("jpeg_quality"))
        retry = float(settings.read("retry_period"))
        max_failures = int(settings.read("reconnect_after_failures"))
        open_timeout = float(settings.read("open_timeout"))
        read_timeout = float(settings.read("read_timeout"))
        NodeParameters.guard(
            self,
            ["jpeg_quality", "retry_period", "reconnect_after_failures", "open_timeout",
             "read_timeout", own + "fps"],
            positive=("jpeg_quality", "retry_period", "reconnect_after_failures",
                      "open_timeout", "read_timeout", own + "fps"),
            fixed=("hw_decode", "retry_period", "reconnect_after_failures", "open_timeout",
                   "read_timeout", own + "fps"),
        )  # fmt: skip
        opener = functools.partial(open_capture, stream.pipeline())
        self.keeper = StreamKeeper(
            lambda: CaptureWorker(opener, retry, max_failures),
            open_timeout,
            read_timeout,
            MAX_ABANDONED,
        )
        self.sent = (None, 0)  # (worker, frame number) of the last published frame
        self.publisher = self.create_publisher(
            CompressedImage, f"cameras/{self.camera}/compressed", qos_profile_sensor_data
        )
        self.diagnostics = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / fps, self.publish_frame, clock=steady)
        self.create_timer(1.0, self.report, clock=steady)
        self.get_logger().info(f"{self.camera}: {stream.url}")

    def publish_frame(self):
        if self.keeper.check():
            self.get_logger().warn(f"{self.camera}: {self.keeper.problem}, starting over")
        number, frame = self.keeper.latest()
        key = (self.keeper.worker, number)
        if frame is None or key == self.sent:
            return
        self.sent = key
        msg = CompressedImage(format="jpeg", data=JpegCodec.encode(frame, self.quality))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.camera
        self.publisher.publish(msg)

    def report(self):
        problem = self.keeper.problem
        status = DiagnosticStatus(
            level=DiagnosticStatus.ERROR if problem else DiagnosticStatus.OK,
            name=f"cameras: {self.camera}",
            message=problem or "streaming",
        )
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(msg)

    def destroy_node(self):
        self.keeper.close()
        super().destroy_node()


def main():
    NodeProcess.run(CameraDriverNode)
