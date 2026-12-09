"""Take tf messages together with the publisher of each.

rclpy leaves the publisher out of its message info, so this takes from the subscription through
librcl. The layouts are those of Jazzy's rmw_message_info_t and rcutils_uint8_array_t.
"""

import ctypes

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

GID_SIZE = 16  # RMW_GID_STORAGE_SIZE
TAKE_FAILED = 401  # RCL_RET_SUBSCRIPTION_TAKE_FAILED: nothing is waiting
VOLATILE = QoSProfile(depth=1000)
LATCHED = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Allocator(ctypes.Structure):
    _fields_ = [(name, ctypes.c_void_p) for name in ("get", "free", "resize", "zeroed", "state")]


class Serialized(ctypes.Structure):
    _fields_ = [
        ("buffer", ctypes.c_void_p),
        ("length", ctypes.c_size_t),
        ("capacity", ctypes.c_size_t),
        ("allocator", Allocator),
    ]


class MessageInfo(ctypes.Structure):
    _fields_ = [
        ("source_timestamp", ctypes.c_int64),
        ("received_timestamp", ctypes.c_int64),
        ("publication_sequence_number", ctypes.c_uint64),
        ("reception_sequence_number", ctypes.c_uint64),
        ("implementation", ctypes.c_char_p),
        ("gid", ctypes.c_uint8 * GID_SIZE),
        ("from_intra_process", ctypes.c_bool),
        ("spare", ctypes.c_uint8 * 64),  # room for a field a later version adds
    ]


class TfTaker:
    """Subscribes tf and tf_static on a node that no executor spins, and is polled instead."""

    def __init__(self, node):
        self._rcl = ctypes.CDLL("librcl.so")
        self._utils = ctypes.CDLL("librcutils.so")
        self._utils.rcutils_get_default_allocator.restype = Allocator
        self._buffer = Serialized()
        allocator = self._utils.rcutils_get_default_allocator()
        self._utils.rcutils_uint8_array_init(
            ctypes.byref(self._buffer), ctypes.c_size_t(4096), ctypes.byref(allocator)
        )
        self._subscriptions = [
            (False, node.create_subscription(TFMessage, "/tf", self._unused, VOLATILE)),
            (True, node.create_subscription(TFMessage, "/tf_static", self._unused, LATCHED)),
        ]

    def _unused(self, _msg):
        raise RuntimeError("the tf listener must not be spun")

    def take(self):
        """Yields (static, TFMessage, publisher gid, received in s) for all that is waiting."""
        for static, subscription in self._subscriptions:
            while True:
                info = MessageInfo()
                with subscription.handle:
                    result = self._rcl.rcl_take_serialized_message(
                        ctypes.c_void_p(subscription.handle.pointer),
                        ctypes.byref(self._buffer),
                        ctypes.byref(info),
                        None,
                    )
                if result == TAKE_FAILED:
                    break
                if result != 0:
                    raise RuntimeError(f"rcl_take_serialized_message returned {result}")
                data = ctypes.string_at(self._buffer.buffer, self._buffer.length)
                msg = deserialize_message(data, TFMessage)
                yield static, msg, bytes(info.gid), info.received_timestamp * 1e-9

    def close(self):
        self._utils.rcutils_uint8_array_fini(ctypes.byref(self._buffer))
