"""Image messages to arrays and back: colour as BGR, depth in metres with NaN where unknown."""

import numpy as np


class CameraFrames:
    """Example:
    frames = CameraFrames(CvBridge(), millimetres=0.001)
    bgr = frames.color(image_msg)
    depth_m = frames.depth(depth_msg)
    """

    def __init__(self, bridge, millimetres):
        self._bridge = bridge
        self._millimetres = millimetres  # m per unit of a 16UC1 depth image

    def color(self, msg):
        return self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def depth(self, msg):
        raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        if raw.dtype == np.uint16:
            depth = raw.astype(np.float32) * self._millimetres
            depth[raw == 0] = np.nan  # 0 is no reading in a 16UC1 image
            return depth
        return raw.astype(np.float32, copy=False)

    def message(self, bgr, header):
        msg = self._bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg.header = header
        return msg

    @staticmethod
    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9
