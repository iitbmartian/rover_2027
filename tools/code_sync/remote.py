"""Reaching the version store of another computer, and running this code there."""

import json
import os
import subprocess

from connect.ssh_command import SSH_FAILED, SshCommand

from .store import HEAD, PLACE, StoreError

# the code of the version itself runs there, so the checkout there may be old, broken or missing
FAR = (
    "set -e; cd; t=$(mktemp -d); trap 'rm -rf \"$t\"' EXIT; "
    f"git --git-dir {PLACE} archive {{version}} tools/code_sync tools/connect tools/stack"
    ' | tar x -C "$t"; python3 "$t/tools/code_sync/far.py"'
)


class NoAnswer(StoreError):
    """The computer cannot be reached."""


class Remote:
    """One other computer, over SSH.

    Example:
        >>> Remote("<user>@<address>").head()
        '5f2c...'
    """

    def __init__(self, target, ask=False, key=""):
        """key: the file of a key to use, for a computer without an SSH configuration."""
        self.target = target
        self._ssh, self._key = SshCommand(target, ask=ask), key

    # -- replaced in the tests by a folder -----------------------------------------------------
    def command(self, script) -> list:
        words = self._ssh.run(script)
        return [words[0], "-i", self._key, *words[1:]] if self._key else words

    def address(self) -> str:
        return f"{self.target}:{PLACE}"

    def environment(self) -> dict:
        shell = self._ssh.shell
        return {
            "GIT_SSH_COMMAND": shell.replace("ssh", f"ssh -i '{self._key}'", 1)
            if self._key
            else shell
        }

    # ------------------------------------------------------------------------------------------
    def run(self, script, text="") -> str:
        done = subprocess.run(self.command(script), input=text, capture_output=True, text=True)
        if done.returncode:
            said = (done.stderr.strip().splitlines() or ["it failed there"])[-1]
            raise (NoAnswer if done.returncode == SSH_FAILED else StoreError)(said)
        return done.stdout

    def head(self) -> str:
        """The newest version there; "" when there is none. Makes the store."""
        return self.run(
            f"[ -f {PLACE}/HEAD ] || {{ mkdir -p .rover && git init -q --bare {PLACE}; }} && "
            f"{{ git --git-dir {PLACE} rev-parse -q --verify {HEAD} || true; }}"
        ).strip()

    def send(self, store, commit, name):
        """Copy a commit there and give it this name."""
        store.git("push", "-q", self.address(), f"+{commit}:{name}", env=self._env())

    def fetch(self, store, name=HEAD):
        """Copy what a name stands for from there."""
        store.git("fetch", "-q", self.address(), name, env=self._env())

    def _env(self):
        return {**os.environ, **self.environment()}

    def far(self, version, order) -> dict:
        """Run far.py of that version there with an order, and return its answer."""
        said = self.run(FAR.format(version=version), json.dumps(order))
        return json.loads(said.strip().splitlines()[-1])
