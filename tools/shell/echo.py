"""How a command is announced before it runs and how its end is reported.

On a terminal with rich the line `$ colcon build` is dim and the end is a ✓ or ✗ with the seconds;
in a pipe or CI both stay exactly as they were: the `$ ` line, and no end line.

Example:
    >>> print(Echo.command("colcon build"))
    $ colcon build
"""

import os

from app.output import rich_wanted

DIM, GREEN, RED, OFF = "\x1b[2m", "\x1b[32m", "\x1b[31m", "\x1b[0m"


class Echo:
    """The lines a shell prints around a command."""

    @staticmethod
    def _styled(text, style) -> str:
        return text if os.environ.get("NO_COLOR") else f"{style}{text}{OFF}"

    @classmethod
    def command(cls, text) -> str:
        line = f"$ {text}"
        return cls._styled(line, DIM) if rich_wanted() else line

    @classmethod
    def finish(cls, code, seconds, name="") -> str:
        """The end line of a long command: ✓ done in 12.3 s, or ✗ failed (exit 2) after 12.3 s."""
        label = f"{name} " if name else ""
        if code == 0:
            return cls._styled(f"✓ {label}done in {seconds:.1f} s", GREEN)
        return cls._styled(f"✗ {label}failed (exit {code}) after {seconds:.1f} s", RED)
