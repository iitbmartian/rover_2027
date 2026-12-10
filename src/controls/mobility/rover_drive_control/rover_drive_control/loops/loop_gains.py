"""The gains of the eight loops as the parameters stand, for the start and for a change."""

from rover_drive_joints.joint_names import JOINTS, STEER_JOINTS

from rover_drive_control.dynamic.node.dynamic_mode import DynamicMode
from rover_drive_control.pid.gain_parameters import GainParameters


class LoopGains:
    """Reads steer.*, drive.* and the per joint groups; with an observer on a loop kind, that kind's
    ki is scaled down (the observer removes steady errors).

    Example:
        gains = LoopGains(node, dynamic_settings_or_None)
        steer, drive, overrides = gains.resolved()
    """

    PREFIXES = ("steer", "drive", *JOINTS)

    def __init__(self, node, dynamic=None):
        self.params = GainParameters(node)
        self.dynamic = dynamic

    def resolved(self):
        """(steer, drive, {joint: own gains})."""
        steer, drive = self.params.shared("steer"), self.params.shared("drive")
        overrides = {}
        for joint in JOINTS:
            own = self.params.joint(joint, steer if joint in STEER_JOINTS else drive)
            if own:
                overrides[joint] = own
        if self.dynamic is None:
            return steer, drive, overrides
        shared = {"steer": steer, "drive": drive}
        for kind in shared:
            on = self.dynamic.parts[f"{kind}_observer"]
            scale = self.dynamic.observer[kind].ki_scale
            shared[kind] = DynamicMode.scaled(shared[kind], on, scale)
            for joint in [j for j in overrides if j.endswith(kind)]:
                overrides[joint] = DynamicMode.scaled(overrides[joint], on, scale)
        return shared["steer"], shared["drive"], overrides

    def per_joint(self):
        """{joint: gains} of all eight."""
        steer, drive, overrides = self.resolved()
        return {j: overrides.get(j, steer if j in STEER_JOINTS else drive) for j in JOINTS}

    def watch(self, allowed, apply):
        """allowed: apply(names) after each accepted change; otherwise every change is refused."""
        if allowed:
            self.params.follow_changes(self.PREFIXES, apply)
        else:
            self.params.refuse_changes(self.PREFIXES)
