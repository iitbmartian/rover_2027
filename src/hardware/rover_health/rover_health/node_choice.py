"""Which health nodes a computer runs: the Pi all five, every other computer only its monitor."""

HUB = "pi"  # the computer that the power box reaches by Wi-Fi, and that judges and summarises
MONITOR = "computer_monitor"
NODES = (
    "power_box_bridge",
    MONITOR,
    "power_health",
    "computer_health",
    "health_summary",
)


class NodeChoice:
    """The nodes of one computer, from the nodes argument of the launch file.

    Example:
        NodeChoice("pi").nodes("")                   # all five
        NodeChoice("jetson").nodes("")               # ("computer_monitor",)
        NodeChoice("jetson").nodes("power_health")   # RuntimeError: the Pi runs it
    """

    def __init__(self, computer):
        self.computer = computer

    def default(self):
        """All five nodes on the Pi, the monitor alone on another computer."""
        return NODES if self.computer == HUB else (MONITOR,)

    def nodes(self, text):
        """The nodes named in a comma separated list, the default for an empty one.

        RuntimeError for an unknown name, and for any node besides the monitor on a computer
        other than the Pi.
        """
        named = [word.strip() for word in text.split(",") if word.strip()]
        wanted = named or list(self.default())
        unknown = [name for name in wanted if name not in NODES]
        if unknown:
            raise RuntimeError(f"unknown nodes {unknown}: the nodes are {list(NODES)}")
        others = [name for name in wanted if name != MONITOR]
        if self.computer != HUB and others:
            raise RuntimeError(
                f"computer {self.computer} runs only {MONITOR}: {others} run on {HUB}"
            )
        return tuple(wanted)
