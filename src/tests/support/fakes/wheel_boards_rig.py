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

UNKNOWN = -32768  # the raw value of a sensors field that is not known


def motor_stamp(nanoseconds):
    """builtin Time fields of a time in ns."""
    sec, nano = divmod(nanoseconds, 1_000_000_000)
    return {"sec": sec, "nanosec": nano}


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
            self.probe.listen(f"hw/{wheel}/command", Stm32BoardCommand, 5000)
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
            motor.limit1 = motor.limit2 = -1
        return state

    # -- the command side ----------------------------------------------------
    def commands(self, wheel):
        """(stamp s, steer duty, drive duty) of each command sent to a wheel board."""
        return [
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.motor1.duty, m.motor2.duty)
            for m in self.probe.messages(f"hw/{wheel}/command")
        ]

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

    def sensors(self, wheel, data, age=0.0, now=None):
        """A sensors frame of the book (four int16: drive and steer current, drive velocity and
        steer angle) as the state its board node publishes, stamped `age` s before now."""
        now = self.probe.get_clock().now() if now is None else now
        stamp = motor_stamp(now.nanoseconds - int(age * 1e9))
        drive_current, steer_current, velocity, angle = struct.unpack("<hhhh", data)

        def scaled(raw, scale):
            return math.nan if raw == UNKNOWN else raw * scale

        state = self.newest[wheel]
        state.frame = "sensors"
        state.header.stamp.sec, state.header.stamp.nanosec = stamp["sec"], stamp["nanosec"]
        state.motor1.angle = scaled(angle, 0.0001)
        state.motor1.current = scaled(steer_current, 0.01)
        state.motor2.velocity = scaled(velocity, 0.001)
        state.motor2.current = scaled(drive_current, 0.01)
        for motor in (state.motor1, state.motor2):
            motor.stamp.sec, motor.stamp.nanosec = stamp["sec"], stamp["nanosec"]
        self.state[wheel].publish(state)

    def limit(self, wheel, data):
        """A limit frame of the book (two bytes): the newest state with the new end stops and the
        stamp of the frame, the motors' own stamps unchanged."""
        state = self.newest[wheel]
        state.frame = "limit"
        state.header.stamp = self.probe.get_clock().now().to_msg()
        state.motor1.limit1, state.motor1.limit2 = int(data[0] != 0), int(data[1] != 0)
        self.state[wheel].publish(state)

    # -- what came out -------------------------------------------------------
    def modules(self):
        """{wheel: module} of the newest wheel feedback, empty before any."""
        found = self.probe.messages("mobility/wheel_feedback", last=1)
        return {m.wheel: m for m in found[0].modules} if found else {}
