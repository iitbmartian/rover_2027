"""Bring files a container command wrote back to the host checkout."""

# Runs the command in its own process group, passes Ctrl+C on to it, then copies what it wrote.
SCRIPT = """count=$1; shift
paths=("${@:1:count}"); shift "$count"
marker=$(mktemp)
set -m
"$@" &
child=$!
trap 'kill -INT -- "-$child" 2>/dev/null' INT TERM
while true; do
  wait "$child"; code=$?
  kill -0 "$child" 2>/dev/null || break
done 2>/dev/null  # silences the shell's job notices, the command keeps its own stderr
for path in "${paths[@]}"; do
  [ -e "$path" ] && find "$path" -type f -newer "$marker" -exec cp --parents -t /host {} +
done
exit "$code"
"""


class OutputFetch:
    """Copies what a run wrote under the paths to the same places in the checkout.
    Example:
        >>> fetch = OutputFetch(repo, ["bags"], "ROVER_HOST_REPO")
        >>> command = ["docker", "run", *fetch.options(), image, *fetch.wrap(["tools/rover"])]
    """

    def __init__(self, repo, paths, host_variable):
        self._repo = repo
        self._paths = list(paths)
        self._host_variable = host_variable

    def options(self) -> list:
        """docker run options: the host's output folders, and where the checkout is."""
        options = []
        for top in dict.fromkeys(path.split("/")[0] for path in self._paths):
            (self._repo / top).mkdir(exist_ok=True)
            options += ["-v", f"{self._repo / top}:/host/{top}"]
        if self._host_variable:
            options += ["-e", f"{self._host_variable}={self._repo}"]
        return options

    def wrap(self, command) -> list:
        if not self._paths:
            return list(command)
        return ["bash", "-c", SCRIPT, "fetch", str(len(self._paths)), *self._paths, *command]
