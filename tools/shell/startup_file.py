"""The startup file of the user's shell, and the lines rover adds to it once."""

import os
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class StartupFile:
    """~/.zshrc when the login shell is zsh, ~/.bashrc for every other shell.

    Example:
        >>> StartupFile(Path("/home/pi"), "/usr/bin/zsh").path
        PosixPath('/home/pi/.zshrc')
    """

    home: Path
    login_shell: str

    @classmethod
    def of_user(cls) -> "StartupFile":
        return cls(Path.home(), os.environ.get("SHELL", ""))

    @property
    def kind(self) -> str:
        """zsh or bash, which is also the suffix of the setup script colcon writes."""
        return "zsh" if Path(self.login_shell).name == "zsh" else "bash"

    @property
    def path(self) -> Path:
        return self.home / f".{self.kind}rc"

    def mentions(self, target: Path) -> bool:
        """Whether the file already names target: in full, with ~ or with $HOME."""
        if not self.path.exists():
            return False
        text = self.path.read_text(encoding="utf-8")
        spellings = {str(target)}
        if target.is_relative_to(self.home):
            rest = target.relative_to(self.home)
            spellings |= {f"~/{rest}", f"$HOME/{rest}", f"${{HOME}}/{rest}"}
        return any(spelling in text for spelling in spellings)

    def add(self, line: str):
        with self.path.open("a", encoding="utf-8") as file:
            file.write(f"\n{line}\n")
