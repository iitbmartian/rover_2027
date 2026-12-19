"""What this laptop knows of the rover's computers: the file in git, the own file, the SSH files."""

from dataclasses import replace
from pathlib import Path

import yaml

from stack.computers import Computers
from stack.network import ComputersError
from stack.own_file import OwnFile

from .ssh_command import SshCommand
from .ssh_profiles import SshProfiles


class Profiles:
    """The one place where a tool gets an address or a folder, and where a new one is kept.

    Example:
        >>> Profiles.of(repo).computers().reach("pi").target
        '<user>@<address>'
    """

    def __init__(self, computers, own, ssh_folder=None):
        self._computers = Path(computers)
        self.own = OwnFile(own)
        self.ssh = SshProfiles(ssh_folder or Path.home() / ".ssh")

    @classmethod
    def of(cls, repo):
        config = yaml.safe_load((Path(repo) / "tools" / "config.yaml").read_text(encoding="utf-8"))
        names = config["processes"]
        return cls(Path(repo) / names["computers"], Path(names["addresses"]).expanduser())

    def computers(self) -> Computers:
        return self.joined(self.own.read())

    def joined(self, own) -> Computers:
        """The computers with these values, without keeping them."""
        return Computers.joined(self._computers, own, self.own.path)

    def save(self, own) -> Computers:
        """Keep the values once they fit, and let the SSH files follow."""
        computers = self.joined(own)
        self.own.write(own)
        self.ssh.refresh(computers)
        return computers

    def remember(self, name, target):
        """Keep user@address for a computer; its alias, such as rover-pi, changes nothing."""
        if target == self.ssh.alias(name):
            return
        if not SshCommand.valid(target):
            raise ComputersError(f"'{target}' is not user@address")
        user, _, address = target.rpartition("@")
        own = self.own.read()
        values = self.with_address(own, name, address)
        values.pop("user", None)
        values |= {"user": user} if user else {}
        if values != own.computers.get(name, {}):
            self.save(replace(own, computers={**own.computers, name: values}))

    def with_address(self, own, name, address) -> dict:
        """The values of a computer with this address; left out when its number gives the same."""
        values = dict(own.computers.get(name, {}))
        values.pop("address", None)
        bare = replace(own, computers={**own.computers, name: values})
        if address and self.joined(bare).get(name).address != address:
            values["address"] = address
        return values

    def take_over(self, name="pi"):
        """Move the address that `rover up` kept in a file of its own before, if none is known."""
        old = self.own.path.with_name("pi")
        if not old.is_file() or self.computers().get(name).address:
            return
        self.remember(name, old.read_text(encoding="utf-8").strip())
        old.unlink()
