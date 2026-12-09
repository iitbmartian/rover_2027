"""rover setup: install what the repository needs."""

import os
from pathlib import Path

from ..base import Command
from ..quality.check import Hooks


class SetupCommand(Command):
    name = "setup"
    group = "Workspace"
    usage = "setup [--ci]"
    description = "install what the repository needs (asks for sudo)"

    def arguments(self, parser):
        parser.add_argument("--ci", action="store_true", help="for the CI container: no git hooks")

    def run(self, args) -> int:
        self._context.ros.require()
        self._system_packages(args.ci)
        if not args.ci:
            self._context.shell.run(["git", "lfs", "install"])
            self._context.shell.run(["git", "lfs", "pull"])
        self._sources()
        if not args.ci:
            self._developer_tools()
        return 0

    def _system_packages(self, ci):
        shell, settings = self._context.shell, self._context.settings.setup
        shell.sudo(["apt-get", "update"])
        extra = () if ci else settings.developer_apt
        shell.sudo(["apt-get", "install", "-y", *settings.apt, *extra])
        if not Path(settings.rosdep_list).exists():
            shell.sudo(["rosdep", "init"])
        shell.run(["rosdep", "update"], check=False)

    def _sources(self):
        """Third party repositories, then the dependencies of every package, root ones included."""
        context, paths = self._context, self._context.settings.paths
        if not context.shell.dry_run:
            context.path("third_party").mkdir(exist_ok=True)
        for repos in sorted(context.path("deps").glob("*.repos")):
            stdin = repos.relative_to(context.repo)
            context.shell.run(["vcs", "import", paths.third_party], stdin=stdin)
        rooted = sorted(x.parent.name for x in context.repo.glob("*/package.xml"))
        options = ["--from-paths", paths.source, *rooted, "--ignore-src", "-r", "-y"]
        options += ["--rosdistro", context.settings.ros.distro]
        context.ros.run(["rosdep", "install", *options])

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
            print(f"{folder} joins the PATH at your next login")
