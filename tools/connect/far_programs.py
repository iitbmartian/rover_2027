"""Which rover programs run on another computer, asked before its files change or it goes off."""

import subprocess

from stack.network import ComputersError

from .ssh_command import SshCommand


def running_from(target, folder):
    """The rover programs that run from the folder there: its nodes, and launches started in it."""
    there = SshCommand.folder(folder)
    script = (
        f"there=$(cd {there} 2>/dev/null && pwd -P) || exit 0\n"
        "for p in /proc/[0-9]*; do\n"
        "  words=$(tr '\\0' ' ' 2>/dev/null <$p/cmdline) || continue\n"
        '  case "$words" in\n'
        '  *"$there/install/"*) echo "${words#*"$there"/install/}" ;;\n'
        '  *"ros2 launch "*) [ "$(readlink $p/cwd)" = "$there" ] && echo "x/${words#*ros2 }" ;;\n'
        "  esac\n"
        "done 2>/dev/null; true"
    )
    done = subprocess.run(
        SshCommand(target, ask=True).run(script), stdout=subprocess.PIPE, text=True
    )
    if done.returncode:
        raise ComputersError("the computer does not say what runs there")
    # <package>/lib/<package>/<program> <arguments>, or x/launch <package> <file>
    found = {
        line[2:].strip() if line.startswith("x/") else line.split(" ")[0].rsplit("/", 1)[-1]
        for line in done.stdout.splitlines()
        if line.strip()
    }
    return sorted(found)
