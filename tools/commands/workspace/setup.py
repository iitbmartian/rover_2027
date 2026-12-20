"""rover setup: install what the repository needs."""

import os
import sys
from pathlib import Path

from shell.startup_file import StartupFile

from ..base import Command
from ..quality.check import Hooks

INSTALL_TRIES = 3


class SetupCommand(Command):
    name = "setup"
    group = "Workspace"
    usage = "setup [--ci] [--panel]"
    description = "install what the repository needs (asks for sudo)"
    summary = "install what the repository needs"
    form_examples = {usage: ("rover setup",)}

    def arguments(self, parser):
        parser.add_argument("--ci", action="store_true", help="for the CI container: no git hooks")
        parser.add_argument(
            "--panel", action="store_true", help="only the Python environment of rover panel"
        )

    def run(self, args) -> int:
        if args.panel:
            self._panel_environment()
            return 0
        self._context.ros.require()
        self._system_packages(args.ci)
        if not args.ci:
            self._context.shell.run(["git", "lfs", "install"])
            self._context.shell.run(["git", "lfs", "pull"])
        self._sources()
        if not args.ci:
            self._panel_environment()
            self._developer_tools()
        return 0

    def _system_packages(self, ci):
        shell, settings = self._context.shell, self._context.settings.setup
        shell.sudo(["apt-get", "update"])
        extra = () if ci else settings.developer_apt
        shell.sudo(["apt-get", "install", "-y", *settings.apt, *extra])
        tools = self._context.path("launcher").parent
        shell.sudo(["python3", tools / "debs.py", tools / "config.yaml"])
        if not Path(settings.rosdep_list).exists():
            shell.sudo(["rosdep", "init"])
        shell.run(["rosdep", "update"], check=False)

    def _sources(self):
        """Third party repositories, then the dependencies of every package."""
        context, paths = self._context, self._context.settings.paths
        if not context.shell.dry_run:
            context.path("third_party").mkdir(exist_ok=True)
        for repos in sorted(context.path("deps").glob("*.repos")):
            stdin = repos.relative_to(context.repo)
            context.shell.run(["vcs", "import", paths.third_party], stdin=stdin)
        options = ["--from-paths", paths.source, "--ignore-src", "-r", "-y"]
        options += ["--rosdistro", context.settings.ros.distro]
        self._install_dependencies(options)

    def _install_dependencies(self, options):
        """rosdep install, tried again after a fresh package index: a mirror can drop a version of a
        package while the third party import runs, and the install then ends with a 404."""
        context = self._context
        for attempt in range(1, INSTALL_TRIES + 1):
            code = context.ros.run(["rosdep", "install", *options], check=False)
            if code == 0:
                return
            if attempt < INSTALL_TRIES:
                print(
                    f"rosdep install failed (try {attempt} of {INSTALL_TRIES}), updating the index"
                )
                context.shell.sudo(["apt-get", "update"])
        sys.exit(code)

    def _panel_environment(self):
        """The panel's environment: Textual from pip, the system packages (rclpy, rich) visible."""
        shell, panel = self._context.shell, self._context.settings.panel
        venv = Path(os.path.expanduser(panel.venv))
        if not (venv / "bin" / "python").is_file():
            shell.run(["python3", "-m", "venv", "--system-site-packages", venv])
        shell.run([venv / "bin" / "python", "-m", "pip", "install", *panel.packages])

    def _developer_tools(self):
        shell = self._context.shell
        hooks = Hooks(self._context.settings.check.hooks)
        shell.run(["pipx", "install", hooks.name], check=False)
        shell.run([hooks.found or hooks.name, "install"])
        self._link()
        print("\nReady. Next: rover build && rover sim")

    def _link(self):
        """Put rover on the path, so it works from any folder of a checkout."""
        folder = Path(os.path.expanduser(self._context.settings.setup.link_dir))
        link = folder / "rover"
        if link.exists() and not link.is_symlink():
            print(f"{link} is a file of its own and stays: remove it to link rover")
            return
        self._context.shell.run(["mkdir", "-p", folder])
        self._context.shell.run(["ln", "-sfn", self._context.path("launcher"), link])
        if str(folder) not in os.environ.get("PATH", "").split(os.pathsep):
            self._add_to_path(folder)

    def _add_to_path(self, folder):
        """Put the link folder on the PATH of new shells, in ~/.bashrc or ~/.zshrc. A program
        cannot change the PATH of the shell that started it, so the command to type is printed."""
        startup = StartupFile.of_user()
        if not startup.mentions(folder) and not self._context.shell.dry_run:
            startup.add(f'export PATH="{folder}:$PATH"  # added by rover setup')
        print(f"\nrover is linked in {folder}. In this terminal run: source {startup.path}")
