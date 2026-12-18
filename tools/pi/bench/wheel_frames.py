"""The wheel board frames the bench window shows, decoded with the class in configs/can. No ROS."""

from dataclasses import dataclass

# frames of the wheel class that the window reads: configs/can/boards.yaml (class wheel)
REPLY, MOTORS, STEER = "heartbeat_reply", "motors", "motor1_sensors"  # STEER: with the limits
SENSOR_CHECK_TYPE = 3  # firmware SENSORS_CHECK: not in the class, so not on ROS
SENSOR_CHECK_BYTES = 4  # firmware CAN_Send_SensorCheck
MAGNET_DETECTED, MAGNET_TOO_WEAK, MAGNET_TOO_STRONG = 0x20, 0x10, 0x08  # AS5600 STATUS bits
BNO_FUSION_RUNNING = 5  # BNO055 SYS_STATUS


@dataclass(frozen=True)
class HeartbeatReply:
    """The board's answer to a heartbeat.

    Example:
        HeartbeatReply(0, 1, 0x5476, 17, 0, ())
    """

    state: int
    protocol: int
    config_hash: int
    last_sequence: int  # of the newest motors frame
    overflows: int  # receive overflows of the board's CAN controller
    bits: tuple  # names of the state bits that are set


@dataclass(frozen=True)
class MotorsSent:
    """One motors frame on its way to the board, duties from -1 to 1.

    Example:
        MotorsSent(drive=0.4, steer=0.0, sequence=12)
    """

    drive: float  # positive forward
    steer: float  # positive left
    sequence: int  # 0: the safe frame

    @property
    def safe(self):
        """True for the stop frame."""
        return self.sequence == 0


@dataclass(frozen=True)
class LimitState:
    """The steering limit switches, True when pressed."""

    left: bool
    right: bool


@dataclass(frozen=True)
class SensorCheck:
    """The board's reply to a sensor check: the AS5600 magnet, the BNO055 and the I2C errors.

    Example:
        >>> SensorCheck.from_bytes(bytes([0x20, 5, 1, 0])).problems()
        ()
    """

    magnet_detected: bool
    magnet_too_weak: bool
    magnet_too_strong: bool
    bno_status: int
    bno_ok: bool
    i2c_errors: int  # low byte of the board's count

    @classmethod
    def from_bytes(cls, data):
        """Decode the 4 reply bytes; ValueError for another length."""
        if len(data) != SENSOR_CHECK_BYTES:
            raise ValueError(f"a sensor check reply has 4 bytes, got {len(data)}")
        magnet, bno, bno_ok, errors = data
        return cls(
            magnet_detected=bool(magnet & MAGNET_DETECTED),
            magnet_too_weak=bool(magnet & MAGNET_TOO_WEAK),
            magnet_too_strong=bool(magnet & MAGNET_TOO_STRONG),
            bno_status=bno,
            bno_ok=bool(bno_ok),
            i2c_errors=errors,
        )

    def problems(self):
        """What is wrong, in words; empty when all is well."""
        found = []
        if not self.magnet_detected:
            found.append("no magnet")
        if self.magnet_too_weak:
            found.append("magnet too weak")
        if self.magnet_too_strong:
            found.append("magnet too strong")
        if self.bno_status != BNO_FUSION_RUNNING or not self.bno_ok:
            found.append("IMU not running")
        if self.i2c_errors:
            found.append(f"{self.i2c_errors} I2C errors")
        return tuple(found)


class WheelFrames:
    """Decodes the frames of one wheel board, by frame type.

    Example:
        frames = WheelFrames(ConfigLoader().load(), "br")
        frames.decode(6, data)  # HeartbeatReply
    """

    def __init__(self, config, wheel):
        node = config.node(wheel)
        can_class = config.can_class(node.class_name)
        self.node_id = node.node_id
        self._shift = config.id_shift
        self._layouts = {
            can_class.frame(n).type: can_class.frame(n) for n in (REPLY, MOTORS, STEER)
        }
        bits = can_class.settings["state_bits"]
        self._bits = sorted((int(bit), name) for name, bit in bits.items())

    def can_id(self, frame_type):
        """The bus id of a frame type of this board."""
        return self.node_id << self._shift | frame_type

    def decode(self, frame_type, data):
        """The frame as a dataclass, None for a type the window does not show, ValueError for a
        wrong length."""
        layout = self._layouts.get(frame_type)
        if layout is None:
            return None
        values = layout.decode(bytes(data))
        if layout.name == REPLY:
            state = int(values["state"])
            return HeartbeatReply(
                state=state,
                protocol=int(values["protocol_version"]),
                config_hash=int(values["config_hash"]),
                last_sequence=int(values["last_sequence"]),
                overflows=int(values["overflows"]),
                bits=tuple(name for bit, name in self._bits if state >> bit & 1),
            )
        if layout.name == MOTORS:
            return MotorsSent(
                drive=round(values["drive"], 3),
                steer=round(values["steer"], 3),
                sequence=int(values["sequence"]),
            )
        return LimitState(left=bool(values["limit1"]), right=bool(values["limit2"]))
