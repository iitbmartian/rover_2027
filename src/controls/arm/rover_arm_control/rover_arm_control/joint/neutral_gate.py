"""Whether a jog may move the arm after a stop: the stick has to be at rest first. No ROS."""

from enum import Enum


class Admit(Enum):
    """What to do with one jog."""

    IGNORE = "ignore"  # deflected while the gate is shut: the arm stays still
    UNLOCK = "unlock"  # the first jog at rest: send one zero, which unlocks the boards
    TAKE = "take"  # the gate is open: the jog moves the arm


class NeutralGate:
    """Holds the jog back after a stop until the operator's arm stick has been at rest.

    The gate is shut at the start and on every stop (the e-stop, leaving joint mode). While it is
    shut a deflected jog is ignored, so a stick held through a stop does not move the arm. The
    first jog with no deflection opens it and asks for one zero command: the actuator boards
    refuse motion until they get a zero (their pause_as_zero is off).

    Example:
        >>> from rover_arm_control.joint.jog_intent import JogIntent
        >>> gate = NeutralGate()
        >>> gate.admit(JogIntent({"base": 1.0})).name  # still held from before the stop
        'IGNORE'
        >>> gate.admit(JogIntent({"base": 0.0}, brake=True)).name  # at rest: send one zero
        'UNLOCK'
        >>> gate.admit(JogIntent({"base": 1.0})).name
        'TAKE'
        >>> gate.shut()  # an e-stop
    """

    def __init__(self):
        self.waiting = True  # for a jog at rest

    def shut(self):
        """A stop: the next motion needs the stick at rest first."""
        self.waiting = True

    def admit(self, intent):
        """What to do with `intent`, a JogIntent."""
        if not self.waiting:
            return Admit.TAKE
        if intent.deflected:
            return Admit.IGNORE
        self.waiting = False
        return Admit.UNLOCK
