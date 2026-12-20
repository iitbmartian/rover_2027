"""panorama_stitcher: serves StitchPanorama. The frames are stitched in a worker thread, so the
node keeps answering cancels and feedback while a stitch takes seconds."""

import os
import threading

import cv2
import numpy as np
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rover_msgs.action import StitchPanorama
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from sensor_msgs.msg import CompressedImage

from rover_bio_control.panorama.panorama_stitcher import (
    CANCELED,
    PanoramaResult,
    PanoramaSettings,
    PanoramaStitcher,
)
from rover_bio_control.settings import PackageFiles
from rover_bio_control.storage.stamped_folder import StampedFolder


class JpegFrames:
    """JPEG messages to BGR images and back."""

    @staticmethod
    def decode(frames):
        """BGR images, or a ValueError that names the first frame that is not a JPEG."""
        images = []
        for i, frame in enumerate(frames):
            image = cv2.imdecode(np.frombuffer(bytes(frame.data), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"frame {i} is not a JPEG")
            images.append(image)
        return images

    @staticmethod
    def encode(image):
        ok, buffer = cv2.imencode(".jpg", image)
        return CompressedImage(format="jpeg", data=buffer.tobytes() if ok else b"")


class PanoramaStitcherNode(Node):
    """Stitches each StitchPanorama goal into a new attempt folder below output_folder.

    Example:
        ros2 run rover_bio_control panorama_stitcher --ros-args \\
            --params-file configs/bio/nodes/panorama_stitcher.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("panorama_stitcher", **node_kwargs)
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        settings = PanoramaSettings(
            hfov_deg=float(read("hfov_deg")),
            max_width=int(read("max_width")),
            min_aspect=float(read("min_aspect")),
        )
        self._root = os.path.expanduser(str(read("output_folder")))
        names = ["hfov_deg", "max_width", "min_aspect"]
        NodeParameters.guard(self, names, positive=names, fixed=(*names, "output_folder"))
        self._stitcher = PanoramaStitcher(settings)
        self._server = ActionServer(
            self,
            StitchPanorama,
            "stitch",
            execute_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def destroy_node(self):
        """Also remove the action server, which Node.destroy_node leaves behind."""
        self._server.destroy()
        super().destroy_node()

    async def on_goal(self, goal_handle):
        """Stitch in a worker thread and await it, then answer with the result."""
        done = Future()
        worker = threading.Thread(target=self._work, args=(goal_handle, done), daemon=True)
        worker.start()
        result = await done
        if result.message == CANCELED:
            goal_handle.canceled()
        elif result.ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return self._answer(result)

    def _work(self, goal_handle, done):
        try:
            done.set_result(self._stitch(goal_handle))
        except Exception as error:  # a failed stitch is an answer, not a dead node
            self.get_logger().error(f"stitch failed: {error}")
            done.set_result(PanoramaResult(False, None, "failed", 0.0, str(error)))

    def _stitch(self, goal_handle):
        goal = goal_handle.request
        images = JpegFrames.decode(goal.frames)
        self._feedback(goal_handle, "stitching")
        angles = list(goal.angles_deg) or None
        folder = StampedFolder.create(self._root, "attempt")

        def before_save():
            if goal_handle.is_cancel_requested:
                return False
            self._feedback(goal_handle, "saving")
            return True

        return self._stitcher.stitch(images, angles, folder, before_save=before_save)

    @staticmethod
    def _feedback(goal_handle, stage):
        goal_handle.publish_feedback(StitchPanorama.Feedback(stage=stage))

    @staticmethod
    def _answer(result):
        answer = StitchPanorama.Result(
            success=result.ok, message=result.message, method=result.method
        )
        if result.image is not None:
            answer.saved_path = str(result.folder / "panorama.jpg")
            answer.panorama = JpegFrames.encode(result.image)
        return answer


def main():
    NodeProcess.run(PanoramaStitcherNode, make_executor=MultiThreadedExecutor)


if __name__ == "__main__":
    main()
