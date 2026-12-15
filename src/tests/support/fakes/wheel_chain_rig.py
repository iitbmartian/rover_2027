"""Fake neighbours of today's wheel chain on the real rover, for the chain cases: the bus side of
the four wheel nodes (can/<w>/rx and tx), mobility/effort_cmd, the brake and the managers' health.

Example:
    rig = WheelRig()
    with ros.running(rig.probe), rig.nodes():
        rig.efforts = {"fr_drive": 1.0}        # published at 20 Hz
        wait_for(lambda: rig.last_duty("fr") == bytes.fromhex("84030000"), 10.0, "the duty")
"""

import struct
from contextlib import ExitStack, contextmanager

from board_case_book import BoardCaseBook
from board_case_nodes import actuator_argv, can_frame, sensor_argv
from rcl_interfaces.srv import GetParameters
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHealth, CanFrame, CanHealth, WheelFeedback
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import NodeProcess, Probe, wait_for
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

MOTORS = 9


class WheelRig:
    """One probe that plays the driver, the controller, the brake and the managers."""

    def __init__(self):
        self.probe = Probe("wheel_chain_rig")
        self.efforts = None  # {joint: effort} published at 20 Hz while set
        self.node_ids = {w: BoardCaseBook.of(w).node_id for w in WHEELS}
        self.hashes = {w: BoardCaseBook.of(w).meta["config_hash"] for w in WHEELS}
        self.rx = {w: self.probe.create_publisher(CanFrame, f"can/{w}/rx", 100) for w in WHEELS}
        for wheel in WHEELS:
            self.probe.listen(f"can/{wheel}/tx", CanFrame, 5000)
        self.effort = self.probe.create_publisher(JointState, "mobility/effort_cmd", 10)
        self.brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.health = self.probe.create_publisher(CanHealth, "can/can0/health", LATCHED)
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

    def tx(self, wheel):
        """(stamp s, data of the first four bytes) of each motors frame sent to a wheel."""
        return [
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, bytes(m.data[:4]))
            for m in self.probe.messages(f"can/{wheel}/tx")
            if m.type == MOTORS
        ]

    def last_duty(self, wheel):
        frames = self.tx(wheel)
        return frames[-1][1] if frames else None

    def report(self, healthy=WHEELS, unhealthy=()):
        """The manager of can0 says which boards are healthy; the others are lost."""
        boards = [BoardHealth(name=w, state=BoardHealth.HEALTHY) for w in healthy]
        boards += [BoardHealth(name=w, state=BoardHealth.LOST) for w in unhealthy]
        self.health.publish(CanHealth(boards=boards))

    def board_frame(self, wheel, kind, data, age=0.0, now=None):
        """Put a frame of the board on can/<wheel>/rx, stamped `age` s before now."""
        now = self.probe.get_clock().now() if now is None else now
        stamp = now.nanoseconds - int(age * 1e9)
        sec, nano = divmod(stamp, 1_000_000_000)
        self.rx[wheel].publish(can_frame(self.node_ids[wheel], kind, data, (sec, nano)))

    def reply(self, wheel, hash_offset=0):
        data = struct.pack("<HBBHBB", 5, 0, 1, self.hashes[wheel] + hash_offset, 3, 0)
        self.board_frame(wheel, 6, data)

    @contextmanager
    def nodes(self, sensors=False, actuators=False):
        """The wheel nodes as processes, up and matched with this rig."""
        with ExitStack() as stack:
            for wheel in WHEELS:
                if actuators:
                    stack.enter_context(NodeProcess(actuator_argv(wheel)))
                if sensors:
                    stack.enter_context(
                        NodeProcess(sensor_argv(wheel, config_hash=self.hashes[wheel]))
                    )
            side = "actuator" if actuators else "sensor"
            wait_for(
                lambda: all(self.rx_ready(w, actuators) for w in WHEELS), 25.0, f"the {side} nodes"
            )
            for wheel in WHEELS:
                request = f"/{wheel}_{side}/get_parameters"
                self.probe.call(GetParameters, request, GetParameters.Request(), 10.0)
            yield

    def rx_ready(self, wheel, actuators):
        if actuators:
            return self.probe.count_publishers(f"can/{wheel}/tx") > 0
        return self.rx[wheel].get_subscription_count() > 0
