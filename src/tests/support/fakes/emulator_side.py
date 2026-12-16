"""The wheel_boards side of a board emulator test: commands out, states and health in.

Example:
    side = EmulatorSide("sim_side")
    with ros.running(emulator, side.probe):
        side.keep_commanding(steer=0.2, drive=0.5)
        wait_for(lambda: side.states("fl"), 10, "a state")
"""

from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState
from rover_node_kit.node.qos import LATCHED
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import Probe


class EmulatorSide:
    """One probe that plays wheel_boards towards an emulator."""

    def __init__(self, name):
        self.probe = Probe(name)
        self.commands = {
            w: self.probe.create_publisher(Stm32BoardCommand, f"hw/{w}/command", 10) for w in WHEELS
        }
        for wheel in WHEELS:
            self.probe.listen(f"hw/{wheel}/state", Stm32BoardState, 100)
            self.probe.listen(f"hw/{wheel}/health", BoardHeartbeat, LATCHED)

    @staticmethod
    def command(steer, drive, stamp=None):
        """An Stm32BoardCommand: motor1 steering duty, motor2 drive duty."""
        msg = Stm32BoardCommand()
        msg.motor1.duty, msg.motor2.duty = float(steer), float(drive)
        if stamp is not None:
            msg.header.stamp = stamp
        return msg

    def send(self, steer=0.0, drive=0.0, wheels=WHEELS, stamp=None):
        """Publish one command to each of the wheels."""
        for wheel in wheels:
            self.commands[wheel].publish(self.command(steer, drive, stamp))

    def keep_commanding(self, steer=0.0, drive=0.0, period=0.02):
        """Publish the same command to every wheel each period. Returns the timer."""
        return self.probe.create_timer(period, lambda: self.send(steer, drive))

    def peers(self):
        """True once every wheel's command topic has a subscriber."""
        return all(pub.get_subscription_count() for pub in self.commands.values())

    def states(self, wheel):
        """The Stm32BoardState messages of one wheel."""
        return self.probe.messages(f"hw/{wheel}/state")

    def health(self, wheel):
        """The BoardHeartbeat messages of one wheel."""
        return self.probe.messages(f"hw/{wheel}/health")

    def all_health(self):
        """True once every wheel has reported its health."""
        return all(self.health(w) for w in WHEELS)

    def all_states(self):
        """True once every wheel has a state."""
        return all(self.states(w) for w in WHEELS)
