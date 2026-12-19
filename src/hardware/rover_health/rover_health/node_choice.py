"""Which health nodes a computer runs: the Pi all four, every other computer only its monitor."""

HUB = "pi"  # the computer that the power box reaches by Wi-Fi, and that judges and summarises
MONITOR = "computer_monitor"
NODES = (
    "power_box_bridge",
    MONITOR,
    "power_health",
    "computer_health",
)


class NodeChoice:
    """The nodes of one computer, from the nodes argument of the launch file.

    Example:
        NodeChoice("pi").nodes("")                   # all four
        NodeChoice("jetson").nodes("")               # ("computer_monitor",)
        NodeChoice("jetson").nodes("power_health")   # RuntimeError: the Pi runs it
        NodeChoice("jetson").graph_name(MONITOR)     # "computer_monitor_jetson"
    """

    def __init__(self, computer):
        self.computer = computer

    def default(self):
        """All four nodes on the Pi, the monitor alone on another computer."""
        return NODES if self.computer == HUB else (MONITOR,)

    def nodes(self, text):
        """The nodes named in a comma separated list, the default for an empty one. The monitor
        may also be written as it is named on the graph, computer_monitor_<computer>.

        RuntimeError for an unknown name, and for any node besides the monitor on a computer
        other than the Pi.
        """
        named = [word.strip() for word in text.split(",") if word.strip()]
        monitor = self.graph_name(MONITOR)
        wanted = [MONITOR if n == monitor else n for n in named] or list(self.default())
        unknown = [name for name in wanted if name not in NODES]
        if unknown:
            raise RuntimeError(f"unknown nodes {unknown}: the nodes are {list(NODES)}")
        others = [name for name in wanted if name != MONITOR]
        if self.computer != HUB and others:
            raise RuntimeError(
                f"computer {self.computer} runs only {MONITOR}: {others} run on {HUB}"
            )
        return tuple(wanted)

    def graph_name(self, name):
        """The name of the node on the ROS graph. Only the monitor runs on several computers, so
        only it ends with the computer's name: three nodes of one name would collide."""
        return f"{name}_{self.computer}" if name == MONITOR else name
