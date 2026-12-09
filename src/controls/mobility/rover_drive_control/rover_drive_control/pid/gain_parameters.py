"""The gain groups of a node's parameters, read once at start."""

from rcl_interfaces.msg import SetParametersResult
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings

from rover_drive_control.pid.pid_gains import GAIN_FIELDS, OPTIONAL_GAINS, PidGains
from rover_drive_control.settings import PackageFiles


class GainParameters:
    """Reads steer.*, drive.* and per joint groups of a node that takes groups from a file.

    Example:
        gains = GainParameters(node)
        steer = gains.shared("steer")
        front_left = gains.joint("fl_steer", steer)  # None without an fl_steer group
    """

    def __init__(self, node):
        self._node = node

    def shared(self, prefix):
        """The gains of a group in which every gain but the optional ones is required."""
        values = self._given(prefix)
        for key in set(GAIN_FIELDS) - set(OPTIONAL_GAINS) - set(values):
            RequiredSettings(self._node, PackageFiles.source(self._node.get_name())).read(
                f"{prefix}.{key}"
            )
        return self._checked(prefix, values)

    def joint(self, joint, base):
        """base with the joint's own gains over it, or None without such a group."""
        values = self._given(joint)
        return self._checked(joint, {**vars(base), **values}) if values else None

    def refuse_changes(self, prefixes):
        """Refuse a later change of any gain under these prefixes."""

        def on_set(parameters):
            for p in parameters:
                if p.name.split(".")[0] in prefixes and "." in p.name:
                    return SetParametersResult(
                        successful=False, reason=f"parameter {p.name} is only read at start"
                    )
            return SetParametersResult(successful=True)

        self._node.add_on_set_parameters_callback(on_set)

    def _given(self, prefix):
        group = NodeParameters.group(self._node, prefix)
        unknown = sorted(set(group) - set(GAIN_FIELDS))
        if unknown:
            raise ValueError(f"unknown gain parameter {prefix}.{unknown[0]}")
        return {key: float(value) for key, value in group.items()}

    @staticmethod
    def _checked(prefix, values):
        gains = PidGains(**values)
        gains.check(prefix)
        return gains
