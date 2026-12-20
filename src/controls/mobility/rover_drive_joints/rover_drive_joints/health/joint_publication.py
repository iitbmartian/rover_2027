"""Which joints go into mobility/joint_states: the steering of all four wheels or nothing."""

from dataclasses import dataclass

from rover_drive_joints.joint_names import JOINTS, STEER_JOINTS


@dataclass(frozen=True)
class Publication:
    """The verdict of one cycle: the joints to publish and the steering joints that held it back."""

    names: tuple
    held_back: tuple

    @property
    def published(self):
        return bool(self.names)


class JointPublication:
    """Decides what goes out. Holds no state.

    All four steering joints must be usable, else nothing is published. A drive joint goes out when
    it is usable and is left out when not: the drive can run on the efforts alone, the steering
    cannot.

    Example:
        verdict = JointPublication.decide(usable)  # usable: the joints with a fresh, fine value
        if verdict.published:
            publish(verdict.names)
    """

    @staticmethod
    def decide(usable):
        """The Publication for the joints that are usable now."""
        held = tuple(joint for joint in STEER_JOINTS if joint not in usable)
        if held:
            return Publication((), held)
        return Publication(tuple(joint for joint in JOINTS if joint in usable), ())

    @staticmethod
    def top_row_text(verdict, reasons):
        """The words of the top row: "published", or "not published: fl_steer magnet_missing, ...".
        reasons: joint -> its reason."""
        if verdict.published:
            return "published"
        held = ", ".join(f"{joint} {reasons.get(joint, 'no_state')}" for joint in verdict.held_back)
        return f"not published: {held}"
