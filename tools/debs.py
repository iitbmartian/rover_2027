#!/usr/bin/env python3
"""Install the .deb files that neither Ubuntu nor ROS has, each checked against its SHA256.

usage: debs.py FILE    tools/config.yaml, or a file with its setup.debs alone. Needs root.

rover setup runs it, and docker/Dockerfile.ci runs the same copy, so both get the same file.
"""

import hashlib
import subprocess
import sys
import tempfile
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import yaml


class Machine:
    """What dpkg and apt do on this computer."""

    def arch(self):
        return self._output(["dpkg", "--print-architecture"])

    def version(self, name):
        """The installed version, "" when the package is not installed."""
        query = ["dpkg-query", "-W", "-f=${db:Status-Status} ${Version}", name]
        status, _, version = self._output(query).partition(" ")
        return version if status == "installed" else ""

    def install(self, path):
        flags = ["-y", "--no-install-recommends", "--allow-downgrades"]  # to the pinned version
        command = ["apt-get", "install", *flags, str(path)]
        subprocess.run(command, check=True, stdin=subprocess.DEVNULL)

    @staticmethod
    def _output(command):
        return subprocess.run(command, capture_output=True, text=True).stdout.strip()


@dataclass(frozen=True)
class Deb:
    """One entry of setup.debs: its name and {version, url with {arch}, sha256 per arch}."""

    name: str
    entry: dict

    def ensure(self, machine):
        """Fetch, check and install, unless the pinned version is there already."""
        if machine.version(self.name) == self.entry["version"]:
            print(f"{self.name} {self.entry['version']} is installed")
            return
        arch = machine.arch()
        if arch not in self.entry["sha256"]:
            sys.exit(f"debs: {self.name} has no file for {arch}")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / f"{self.name}.deb"
            urllib.request.urlretrieve(self.entry["url"].format(arch=arch), path)
            found = hashlib.sha256(path.read_bytes()).hexdigest()
            if found != self.entry["sha256"][arch]:
                sys.exit(f"debs: {self.name} has SHA256 {found}, not the pinned one")
            path.parent.chmod(0o755)  # apt reads the file as its own user
            machine.install(path)


def main(argv):
    if len(argv) != 1:
        sys.exit(__doc__)
    config = yaml.safe_load(Path(argv[0]).read_text(encoding="utf-8"))
    for name, entry in config["setup"]["debs"].items():
        Deb(name, entry).ensure(Machine())


if __name__ == "__main__":
    main(sys.argv[1:])
