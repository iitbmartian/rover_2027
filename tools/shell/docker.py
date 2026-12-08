"""On Windows: run the command inside the ROS 2 container of src/tests/tools/local."""

import sys


class DockerShell:
    """Hands a rover command line to in_jazzy.py, which works on a copy of the checkout."""

    def __init__(self, shell, container, launcher, outputs, host_variable):
        """outputs: paths in the checkout whose new files come back from the container."""
        self._shell = shell
        self._container = container
        self._launcher = launcher  # path inside the copy of the checkout
        self._outputs = outputs
        self._host_variable = host_variable

    def forward(self, words) -> int:
        """words: the command and its arguments. setup builds the container image."""
        fetch = ["--fetch", *self._outputs, "--host-variable", self._host_variable]
        action = ["setup"] if words[0] == "setup" else ["run", *fetch, "--", self._launcher, *words]
        return self._shell.run([sys.executable, self._container, *action], check=False)
