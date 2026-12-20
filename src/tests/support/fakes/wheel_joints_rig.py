"""Fake neighbours of wheel_joints for the chain cases: the four wheel board nodes (hw/<w>/state,
hw/<w>/health and the commands they receive on hw/<w>/controls_command), the controller's
mobility/effort_cmd and the brake.

Example:
    rig = JointsRig()
    with ros.running(rig.probe, node):
        rig.report()                              # every board ready
        rig.efforts = {"fr_drive": 1.0}           # published at 20 Hz
        wait_for(lambda: rig.last_duty("fr") == (0.0, 0.9), 10.0, "the duty")
"""

from diagnostic_msgs.msg import DiagnosticArray
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import (
    BoardHeartbeat,
    Stm32BoardCommand,
    Stm32BoardState,
    Stm32Encoder,
    Stm32Imu,
    Stm32MagneticEncoder,
    Stm32MotorState,
)
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header


class JointsRig:
    """One probe that plays the board nodes, the controller and the brake."""

    def __init__(self):
        self.probe = Probe("wheel_joints_rig")
        self.efforts = None  # {joint: effort} published at 20 Hz while set
        self.limits = None  # {wheel: (limit1, limit2)} of the states published at 20 Hz while set
        self.magnets = {}  # {wheel: magnet count of the steering}, 0 for a wheel not named
        self.drive_counts = {}  # {wheel: quadrature count of the drive}, 0 for a wheel not named
        self.keep_ready = False  # True: every board reports ready at 20 Hz, as a running one does
        self.state = {
            w: self.probe.create_publisher(Stm32BoardState, f"hw/{w}/state", 100) for w in WHEELS
        }
        self.heartbeats = {
            w: self.probe.create_publisher(BoardHeartbeat, f"hw/{w}/health", LATCHED)
            for w in WHEELS
        }
        for wheel in WHEELS:
            self.probe.listen(f"hw/{wheel}/controls_command", Stm32BoardCommand, 5000)
        self.effort = self.probe.create_publisher(JointState, "mobility/effort_cmd", 10)
        self.brake = self.probe.create_publisher(Bool, "safety/brake", LATCHED)
        self.probe.listen("mobility/joint_health", DiagnosticArray, 1000)
        self.probe.listen("mobility/joint_states", JointState, 1000)
        self.probe.create_timer(0.05, self._publish)

    def _publish(self):
        if self.keep_ready:
            self.report()
        if self.efforts is not None:
            self.effort.publish(self.effort_message(self.efforts))
        if self.limits is not None:
            for wheel in WHEELS:
                self.send_state(wheel, *self.limits.get(wheel, (0, 0)))

    def send_state(self, wheel, limit1=0, limit2=0):
        """A board state with fresh stamps, the counts set on the rig and these end stop values."""
        clock = self.probe.get_clock().now()
        now = clock.to_msg()
        board_time = float(clock.nanoseconds // 1_000_000 % 64)

        def motor(count=0, magnet=0):
            return Stm32MotorState(
                stamp=now,
                board_time=board_time,
                board_time_range=64.0,
                limit1=limit1,
                limit2=limit2,
                encoder=Stm32Encoder(count=float(count), range=65536.0),
                magnetic_encoder=Stm32MagneticEncoder(count=float(magnet), range=4096.0),
                imu=Stm32Imu(gyro_rate=0.0),
            )

        self.state[wheel].publish(
            Stm32BoardState(
                header=Header(stamp=now),
                board=wheel,
                motor1=motor(magnet=self.magnets.get(wheel, 0)),
                motor2=motor(count=self.drive_counts.get(wheel, 0)),
            )
        )

    @staticmethod
    def effort_message(efforts):
        """mobility/effort_cmd with the efforts named, every other joint 0."""
        return JointState(name=list(JOINTS), effort=[float(efforts.get(j, 0.0)) for j in JOINTS])

    # -- the command side ----------------------------------------------------
    def commands(self, wheel):
        """(stamp s, steer duty, drive duty) of each command sent to a wheel board."""
        return [
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.motor1.duty, m.motor2.duty)
            for m in self.probe.messages(f"hw/{wheel}/controls_command")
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
            self.heartbeats[wheel].publish(msg)

    # -- what came out -------------------------------------------------------
    def joint_states(self):
        """The JointState messages of mobility/joint_states."""
        return self.probe.messages("mobility/joint_states")

    def health(self):
        """The statuses of the newest mobility/joint_health by name, empty before any."""
        found = self.probe.messages("mobility/joint_health", last=1)
        return {st.name: st for st in found[0].status} if found else {}
