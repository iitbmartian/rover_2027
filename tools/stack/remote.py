"""A level of another computer: the same command, run there over SSH."""

import shlex


class Remote:
    """Runs `tools/rover <action> --here <levels>` on a computer of computers.yaml.

    Every computer has the same checkout and the same `rover`, so a level runs the same
    everywhere. --here keeps the other computer from placing the levels again.

    Example:
        >>> Remote(shell, computers).run("pi", "up", ["can", "boards"])
        $ ssh <user>@<pi-address> 'cd ~/rover_2027_main && tools/rover up --here --plain can boards'
        0
    """

    def __init__(self, shell, computers):
        self._shell = shell
        self._computers = computers

    def command(self, computer, action, levels, flags=()) -> list:
        """The ssh command line, one string for the far side."""
        target = self._computers.get(computer)
        words = [action, "--here", "--plain", *flags, *levels]
        # the checkout stays unquoted so that ~ is the far home folder
        far = f"cd {self._computers.checkout} && tools/rover " + " ".join(
            shlex.quote(str(w)) for w in words
        )
        return ["ssh", "-o", "BatchMode=yes", target.target, far]

    def run(self, computer, action, levels, flags=()) -> int:
        """The exit code of the far command; its output comes through as it is printed."""
        return self._shell.run(self.command(computer, action, levels, flags), check=False)
