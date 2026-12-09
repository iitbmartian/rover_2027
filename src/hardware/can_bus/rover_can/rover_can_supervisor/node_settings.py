"""Reads the settings of can_supervisor from the parameters of its node, none from code."""

from rover_node_kit.node.parameters import NodeParameters, RequiredSettings

from rover_can_supervisor.setting_names import COUNTS, NAMES, NUMBERS, SOURCE, SWITCHES, TEXTS
from rover_can_supervisor.supervisor_settings import SupervisorSettings


class SettingsReader:
    """Declares every parameter of the node and reads it. Holds no state.

    Example:
        settings = SettingsReader.read(node)
        settings.period   # s between two summaries
    """

    @staticmethod
    def read(node):
        """The SupervisorSettings; a missing parameter stops the node by name.

        Numbers must be finite and not negative, the periods above zero, and none changes while the
        node runs.
        """
        read = RequiredSettings(node, SOURCE).read
        values = {name: read(name) for name in (*NUMBERS, *COUNTS, *SWITCHES, *TEXTS, *NAMES)}
        for name in NUMBERS:
            values[name] = float(values[name])
        NodeParameters.guard(
            node,
            (*NUMBERS, *COUNTS),
            positive=(
                "period",
                "status_rate",
                "manager_timeout",
                "state_timeout",
                "collect_period",
                "command_limit",
            ),
            fixed=tuple(values),
        )
        return SupervisorSettings(values)
