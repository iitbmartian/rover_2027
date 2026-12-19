"""Fake neighbours of wheel_boards for the chain cases: the four wheel board nodes (hw/<w>/state,
hw/<w>/health and the commands they receive), the controller's mobility/effort_cmd and the brake.

Example:
    rig = BoardsRig()
    with ros.running(rig.probe, node):
        rig.report()                              # every board ready
        rig.efforts = {"fr_drive": 1.0}           # published at 20 Hz
        wait_for(lambda: rig.last_duty("fr") == (0.0, 0.9), 10.0, "the duty")
"""

import math
import struct

from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState, WheelFeedback
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

RATE_SCALE = 0.00109083  # rad/s per count of the steering rate sensor: 1/16 deg/s
CURRENT_SCALE = {"motor1": 0.1, "motor2": 0.25}  # A per count of the 8 bit current
BOARD_TIME_RANGE, MAGNET_RANGE, ENCODER_RANGE = 64.0, 4096.0, 65536.0


def motor_stamp(nanoseconds):
    """builtin Time fields of a time in ns."""
    sec, nano = divmod(nanoseconds, 1_000_000_000)
    return {"sec": sec, "nanosec": nano}


# where wheel_boards of the real rover sends its duties: the command mux of each board
# (configs/mobility/targets/real_drive.yaml)
COMMAND_TOPIC = "hw/{wheel}/controls_command"


class BoardsRig:
    """One probe that plays the board nodes, the controller and the brake."""

    def __init__(self):
        self.probe = Probe("wheel_boards_rig")
        self.efforts = None  # {joint: effort} published at 20 Hz while set
        self.state = {
            w: self.probe.create_publisher(Stm32BoardState, f"hw/{w}/state", 100) for w in WHEELS
        }
        self.health = {
            w: self.probe.create_publisher(BoardHeartbeat, f"hw/{w}/health", LATCHED)
            for w in WHEELS
        }
        self.newest = {w: self._empty_state(w) for w in WHEELS}
        for wheel in WHEELS:
            self.probe.listen(COMMAND_TOPIC.format(wheel=wheel), Stm32BoardCommand, 5000)
        self.effort = self.probe.create_publisher(JointState, "mobility/effort_cmd", 10)
        self.brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.probe.listen("mobility/wheel_feedback", WheelFeedback, 1000)
        self.probe.listen("mobility/joint_states", JointState, 1000)
        self.probe.create_timer(0.05, self._publish)

    def _publish(self):
        if self.efforts is not None:
            self.effort.publish(self.effort_message(self.efforts))

    @staticmethod
    def effort_message(efforts):
        """mobility/effort_cmd with the efforts named, every other joint 0."""
        return JointState(name=list(JOINTS), effort=[float(efforts.get(j, 0.0)) for j in JOINTS])

    @staticmethod
    def _empty_state(wheel):
        state = Stm32BoardState(board=wheel)
        for motor in (state.motor1, state.motor2):
            motor.angle = motor.angle_range = motor.velocity = motor.current = math.nan
            motor.board_time = motor.board_time_range = motor.encoder = math.nan
            motor.encoder_range = motor.magnet = motor.magnet_range = motor.rate = math.nan
            motor.limit1 = motor.limit2 = -1
        return state

    # -- the command side ----------------------------------------------------
    def commands(self, wheel):
        """(stamp s, steer duty, drive duty) of each command sent to a wheel board."""
        return [
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.motor1.duty, m.motor2.duty)
            for m in self.probe.messages(COMMAND_TOPIC.format(wheel=wheel))
        ]

    def end_stops(self, wheel):
        """(end_zero, end_limit, steer duty) of each command sent to a wheel board."""
        messages = self.probe.messages(COMMAND_TOPIC.format(wheel=wheel))
        return [(m.end_zero, m.end_limit, m.motor1.duty) for m in messages]

    def last_duty(self, wheel):
        """(steer duty, drive duty) of the newest command, None before any."""
        found = self.commands(wheel)
        return found[-1][1:] if found else None

    # -- the board side ------------------------------------------------------
    def report(self, healthy=WHEELS, unready=(), flags=None):
        """The board nodes say which boards are ready. flags: wheel -> status bits set."""
        flags = flags or {}
        stamp = self.probe.get_clock().now().to_msg()
        for wheel in (*healthy, *unready):
            msg = BoardHeartbeat(
                board=wheel, ready=wheel not in unready, flags=flags.get(wheel, [])
            )
            msg.header.stamp = stamp
            self.health[wheel].publish(msg)

    def motor_frames(self, wheel, steer, drive, age=0.0, now=None):
        """The two motor sensor frames of the book (8 bytes each) as the state their board node
        publishes, stamped `age` s before now. The board clock of the frames is the stamp in ms
        modulo 64, so two frames 20 ms apart in age are 20 ms apart on the board."""
        now = self.probe.get_clock().now() if now is None else now
        nanoseconds = now.nanoseconds - int(age * 1e9)
        stamp = motor_stamp(nanoseconds)
        state = self.newest[wheel]
        state.frame = "motor1_sensors"
        state.header.stamp.sec, state.header.stamp.nanosec = stamp["sec"], stamp["nanosec"]
        clock = float(nanoseconds // 1_000_000 % 64)
        for motor, name, data in ((state.motor1, "motor1", steer), (state.motor2, "motor2", drive)):
            self._unpack(motor, name, data, clock)
            motor.stamp.sec, motor.stamp.nanosec = stamp["sec"], stamp["nanosec"]
        self.state[wheel].publish(state)

    @staticmethod
    def _unpack(motor, name, data, clock):
        """The values of one motor sensor frame, packed with literal formats: byte 0 holds the
        limits in its top bits (its time bits are replaced by `clock`), then int8 current, uint16
        encoder, uint16 magnet and int16 rate; 0xFFFF, -32768 and -128 are unknown."""
        flags, current, encoder, magnet, rate = struct.unpack("<BbHHh", data)
        motor.board_time, motor.board_time_range = clock, BOARD_TIME_RANGE
        motor.limit1, motor.limit2 = (flags >> 6) & 1, (flags >> 7) & 1
        motor.current = math.nan if current == -128 else current * CURRENT_SCALE[name]
        motor.encoder, motor.encoder_range = float(encoder), ENCODER_RANGE
        motor.magnet = math.nan if magnet == 0xFFFF else float(magnet)
        motor.magnet_range = MAGNET_RANGE
        motor.rate = math.nan if rate == -32768 else rate * RATE_SCALE

    def limit(self, wheel, steer_limits):
        """The newest state again, with the same sample times and the limit bits of one byte (bit 6
        limit1, bit 7 limit2) on the steering: a state that carries no new sample."""
        state = self.newest[wheel]
        state.motor1.limit1, state.motor1.limit2 = (steer_limits >> 6) & 1, (steer_limits >> 7) & 1
        self.state[wheel].publish(state)

    # -- what came out -------------------------------------------------------
    def modules(self):
        """{wheel: module} of the newest wheel feedback, empty before any."""
        found = self.probe.messages("mobility/wheel_feedback", last=1)
        return {m.wheel: m for m in found[0].modules} if found else {}
