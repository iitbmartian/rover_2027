"""A process of another computer: the same command, run there over SSH."""

import shlex


class Remote:
    """Runs `tools/rover <action> --here <processes>` on a computer of computers.yaml.

    Every computer has the same checkout and the same `rover`, so a process runs the same
    everywhere. --here keeps the other computer from placing the processes again, and --computer
    tells it its name, which the health monitor is named after.

    Example:
        >>> Remote(shell, computers).run("pi", "up", ["can"])
        $ ssh <user>@<address> 'cd ~/rover && tools/rover up can --here --plain --computer pi'
        0
    """

    def __init__(self, shell, computers):
        self._shell = shell
        self._computers = computers

    def command(self, computer, action, processes, flags=()) -> list:
        """The ssh command line, one string for the far side. ComputersError without an address."""
        target = self._computers.reach(computer)
        # the processes first: `rover up` followed by an option is the dashboard
        words = [action, *processes, "--here", "--plain", "--computer", computer, *flags]
        # the checkout stays unquoted so that ~ is the far home folder
        far = f"cd {self._computers.checkout_on(computer)} && tools/rover " + " ".join(
            shlex.quote(str(w)) for w in words
        )
        return ["ssh", "-o", "BatchMode=yes", target.target, far]

    def run(self, computer, action, processes, flags=()) -> int:
        """The exit code of the far command; its output comes through as it is printed."""
        return self._shell.run(self.command(computer, action, processes, flags), check=False)
