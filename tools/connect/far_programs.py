"""Which rover programs run on another computer, asked before its files change or it goes off."""

import subprocess

from stack.network import ComputersError

from .ssh_command import SshCommand


def running_script(folder) -> str:
    """Bash that lists what runs from a folder (a word of the shell), for running_names()."""
    return (
        f"there=$(cd {folder} 2>/dev/null && pwd -P) || exit 0\n"
        "for p in /proc/[0-9]*; do\n"
        # builtins only: a program for each of some hundred processes takes a second
        "  mapfile -d '' -t words <$p/cmdline || continue\n"
        '  words="${words[*]} "\n'
        '  case "$words" in\n'
        '  *"$there/install/"*) echo "${words#*"$there"/install/}" ;;\n'
        '  *"ros2 launch "*) [ "$(readlink $p/cwd)" = "$there" ] && echo "x/${words#*ros2 }" ;;\n'
        "  esac\n"
        "done 2>/dev/null; true"
    )


def running_names(text) -> list:
    """The programs in the lines of running_script()."""
    # <package>/lib/<package>/<program> <arguments>, or x/launch <package> <file>
    found = {
        line[2:].strip() if line.startswith("x/") else line.split(" ")[0].rsplit("/", 1)[-1]
        for line in text.splitlines()
        if line.strip()
    }
    return sorted(found)


def running_from(target, folder):
    """The rover programs that run from the folder there: its nodes, and launches started in it."""
    script = running_script(SshCommand.folder(folder))
    done = subprocess.run(
        SshCommand(target, ask=True).run(script), stdout=subprocess.PIPE, text=True
    )
    if done.returncode:
        raise ComputersError("the computer does not say what runs there")
    return running_names(done.stdout)
