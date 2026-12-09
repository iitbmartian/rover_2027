"""Which wheel joints have old feedback, and how to say so. No ROS."""

from dataclasses import dataclass, field

from rover_drive_adapter.joints.joint_names import JOINTS


@dataclass(frozen=True)
class StaleFeedback:
    """The joints without fresh feedback, each with its age in s (infinite: never had any).

    A wheel is stale when one of its two joints is.

    Example:
        >>> StaleFeedback({"fl_drive": 0.4}).text()
        'fl: no feedback for 0.4 s'
    """

    ages: dict = field(default_factory=dict)  # joint -> s

    def __bool__(self):
        return bool(self.ages)

    @property
    def joints(self):
        """The stale joints."""
        return frozenset(self.ages)

    @property
    def everything(self):
        """True when no joint has fresh feedback."""
        return len(self.ages) == len(JOINTS)

    def wheels(self):
        """{wheel: age in s of its oldest stale joint}, in joint order."""
        found = {}
        for joint in JOINTS:
            if joint in self.ages:
                wheel = joint.split("_")[0]
                found[wheel] = max(found.get(wheel, 0.0), self.ages[joint])
        return found

    def text(self):
        """One line naming each stale wheel, as 'fl: no feedback for 0.4 s'."""
        parts = []
        for wheel, age in self.wheels().items():
            since = "yet" if age == float("inf") else f"for {age:.1f} s"
            parts.append(f"{wheel}: no feedback {since}")
        return ", ".join(parts)
