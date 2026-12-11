"""Pull the MJPEG stream from one BIOBOX (ESP32-CAM) and publish it as
sensor_msgs/CompressedImage.
 
The ESP pushes JPEG frames over one long HTTP connection (multipart/x-mixed-replace).
A background thread reads that stream as fast as the ESP sends frames and keeps only
the newest one. A ROS timer publishes the newest frame at `fps` Hz.
`fps` can be changed while running:  ros2 param set /biobox_1/camera_node fps 15.0
The JPEG bytes are published unchanged, without decoding and re-encoding.
 
Topic: <namespace>/image_raw/compressed  (image_transport "compressed" layout, so
rqt_image_view and `image_transport republish` work with it).
"""
 
import array
import re
import threading
 
import rclpy
import requests
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
 
# Each part the ESP sends looks like:
#   Content-Type: image/jpeg\r\nContent-Length: 12345\r\n\r\n<jpeg bytes>\r\n--BOUNDARY\r\n
CONTENT_LENGTH_RE = re.compile(rb'Content-Length:\s*(\d+)\r\n\r\n', re.IGNORECASE)
JPEG_SOI = b'\xff\xd8'
 
 
class MjpegParser:
    """Splits a multipart MJPEG byte stream into JPEG frames using Content-Length."""
 
    def __init__(self, max_frame_bytes=2 * 1024 * 1024):
        self.max_frame_bytes = max_frame_bytes
        self.buf = bytearray()
        self.pending = None  # (start, end) of the frame body we are waiting for
        self.bad_frames = 0
 
    def reset(self):
        self.buf.clear()
        self.pending = None
 
    def feed(self, data):
        """Add bytes and return a list of complete JPEG frames (bytes).""" 
        self.buf.extend(data)
        frames = []
        while True:
            if self.pending is None:
                m = CONTENT_LENGTH_RE.search(self.buf)
                if m is None:
                    # No header yet. Keep a small tail in case a header is split
                    # across two reads, but never let junk grow without limit.
                    if len(self.buf) > self.max_frame_bytes:
                        del self.buf[:-64]
                    break
                length = int(m.group(1))
                start = m.end()
                if length == 0 or length > self.max_frame_bytes:
                    # Empty or absurd frame (e.g. the firmware's width<=400 path).
                    self.bad_frames += 1
                    del self.buf[:start]
                    continue
                self.pending = (start, start + length)
 
            start, end = self.pending
            if len(self.buf) < end:
                break  # wait for the rest of this frame
 
            jpeg = bytes(self.buf[start:end])
            del self.buf[:end]
            self.pending = None
            if jpeg[:2] == JPEG_SOI:
                frames.append(jpeg)
            else:
                self.bad_frames += 1
        return frames
 
 
class BioboxCameraNode(Node):
 
    def __init__(self):
        super().__init__('camera_node')
 
        self.declare_parameter('host', '10.166.113.69')
        self.declare_parameter('stream_port', 80)
        self.declare_parameter('stream_path', '/')
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('frame_id', 'biobox_camera')
        self.declare_parameter('image_format', 'bgr8; jpeg compressed bgr8')
        self.declare_parameter('connect_timeout', 3.0)
        self.declare_parameter('read_timeout', 5.0)
        self.declare_parameter('reconnect_delay', 2.0)
        # false: publish each camera frame once (published rate = min(fps, camera fps))
        # true:  always publish at fps, repeating the last frame if needed
        self.declare_parameter('publish_duplicates', False)
        self.declare_parameter('stats_period', 10.0)
 
        host = self.get_parameter('host').value
        port = self.get_parameter('stream_port').value
        path = self.get_parameter('stream_path').value
        if not path.startswith('/'):
            path = '/' + path
        self.url = f'http://{host}:{port}{path}'
 
        self.frame_id = self.get_parameter('frame_id').value
        self.image_format = self.get_parameter('image_format').value
        self.connect_timeout = float(self.get_parameter('connect_timeout').value)
        self.read_timeout = float(self.get_parameter('read_timeout').value)
        self.reconnect_delay = float(self.get_parameter('reconnect_delay').value)
        self.publish_duplicates = bool(self.get_parameter('publish_duplicates').value)
        rate = float(self.get_parameter('fps').value)
        if rate <= 0.0:
            raise ValueError('fps must be > 0')
 
        # RELIABLE publisher: it is compatible with both reliable and best-effort
        # subscribers (rqt_image_view, rosbag, the viewer node). Depth 1 keeps
        # only the newest frame, so slow subscribers never see old ones.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(CompressedImage, 'image_raw/compressed', qos)
 
        self._lock = threading.Lock()
        self._latest = None          # (jpeg_bytes, stamp)
        self._latest_seq = 0
        self._published_seq = 0
        self._rx_count = 0
        self._pub_count = 0
        self._parser = MjpegParser()
        self._connected = False
        self._stop = threading.Event()
        self._response = None
 
        self.fps = rate
        self._publish_timer = self.create_timer(1.0 / rate, self._publish_latest)
        self.add_on_set_parameters_callback(self._on_params)
        stats_period = float(self.get_parameter('stats_period').value)
        if stats_period > 0.0:
            self._stats_period = stats_period
            self.create_timer(stats_period, self._report_stats)
 
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f'Streaming {self.url} -> {self.pub.topic_name} at up to {rate:.1f} Hz')
 
    # ------------------------------------------------------------ live tuning
    def _on_params(self, params):
        """Allow `fps` and `publish_duplicates` to be changed at runtime.""" #publish duplicates should be true if somewhere down the line a fixed frame rate is required

        for p in params:
            if p.name == 'fps':
                try:
                    new_fps = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason='fps must be a number')
                if new_fps <= 0.0:
                    return SetParametersResult(successful=False, reason='fps must be > 0')
        for p in params:
            if p.name == 'fps':
                self.fps = float(p.value)
                self.destroy_timer(self._publish_timer)
                self._publish_timer = self.create_timer(1.0 / self.fps, self._publish_latest)
                self.get_logger().info(f'fps set to {self.fps:.1f}')
            elif p.name == 'publish_duplicates':
                self.publish_duplicates = bool(p.value)
        return SetParametersResult(successful=True)
 
    # ---------------------------------------------------------------- reader
    def _reader_loop(self):
        session = requests.Session()
        while not self._stop.is_set():
            try:
                with session.get(self.url, stream=True,
                                 timeout=(self.connect_timeout, self.read_timeout)) as resp:
                    resp.raise_for_status()
                    self._response = resp
                    self._parser.reset()
                    self._connected = True
                    self.get_logger().info(f'Connected to {self.url}')
                    # chunk_size=None yields data as soon as it arrives.
                    for chunk in resp.iter_content(chunk_size=None):
                        if self._stop.is_set():
                            break
                        if not chunk:
                            continue
                        for jpeg in self._parser.feed(chunk):
                            stamp = self.get_clock().now().to_msg()
                            with self._lock:
                                self._latest = (jpeg, stamp)
                                self._latest_seq += 1
                                self._rx_count += 1
                    if not self._stop.is_set():
                        self.get_logger().warn('Stream ended by the camera, reconnecting')
            except requests.RequestException as exc:
                if not self._stop.is_set():
                    self.get_logger().warn(
                        f'Camera {self.url} unreachable ({type(exc).__name__}: {exc}); '
                        f'retrying in {self.reconnect_delay:.0f}s',
                        throttle_duration_sec=10.0)
            except Exception as exc:  # never let the thread die silently
                if not self._stop.is_set():
                    self.get_logger().error(f'Unexpected stream error: {exc!r}')
            finally:
                self._connected = False
                self._response = None
            self._stop.wait(self.reconnect_delay)
        session.close()
 
    # ------------------------------------------------------------- publisher
    def _publish_latest(self):
        with self._lock:
            latest = self._latest
            seq = self._latest_seq
        if latest is None:
            return
        if seq == self._published_seq and not self.publish_duplicates:
            return  # no new frame from the camera since last publish
        jpeg, stamp = latest
 
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = self.image_format
        msg.data = array.array('B', jpeg)
        self.pub.publish(msg)
        self._published_seq = seq
        self._pub_count += 1
 
    def _report_stats(self): #what does this do?
        with self._lock:
            rx, self._rx_count = self._rx_count, 0
        pub, self._pub_count = self._pub_count, 0
        p = self._stats_period
        state = 'connected' if self._connected else 'DISCONNECTED'
        self.get_logger().info(
            f'[{state}] camera sends {rx / p:.1f} fps, published {pub / p:.1f} fps '
            f'(fps setting {self.fps:.1f}), '
            f'bad frames total {self._parser.bad_frames}')
 
    def destroy_node(self):
        self._stop.set()
        resp = self._response
        if resp is not None:
            try:
                resp.close()  # unblocks iter_content
            except Exception:
                pass
        self._thread.join(timeout=2.0)
        super().destroy_node()
 
 
def main(args=None):
    rclpy.init(args=args)
    node = BioboxCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
 
 
if __name__ == '__main__':
    main()
 
