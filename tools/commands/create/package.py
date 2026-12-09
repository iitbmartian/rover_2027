"""rover create: a new package from a template, green in CI from the first commit."""

import argparse
import re
import sys

from ..base import Command
from .finish import Formatter, TestRunnerManifest
from .templates import TEMPLATES, PackageSpec

NAME = r"[a-z][a-z0-9_]*"


class CreateCommand(Command):
    """Writes the package into src/<group> and its tests into src/tests/<layer>/<group>.
    A group is a folder of config.yaml, such as hardware/can_bus.

    Example: rover create controls rover_arm --type library
    """

    name = "create"
    group = "Workspace"
    usage = "create <group> <name> [--type <type>]"
    description = "create a package with its tests"
    on_host = True  # the files it writes belong in the checkout

    def arguments(self, parser):
        defaults = self._context.settings.create
        parser.formatter_class = argparse.RawDescriptionHelpFormatter
        types = (f"  {name:<10}{kind.summary}" for name, kind in TEMPLATES.items())
        parser.epilog = "\n".join(["types:", *types])
        parser.add_argument("group", choices=defaults.groups)
        parser.add_argument("package", metavar="name")
        parser.add_argument("--type", choices=sorted(TEMPLATES), default="python")
        parser.add_argument("--owner", default=defaults.maintainer)
        parser.add_argument("--desc", default=defaults.description)

    def run(self, args) -> int:
        if not re.fullmatch(NAME, args.package):
            sys.exit("a package name uses lowercase letters, digits and underscores")
        spec = self._spec(args)
        if (spec.folder / "package.xml").exists():
            sys.exit(f"{spec.folder} already has a package.xml")
        folder = spec.folder.relative_to(self._context.repo)
        if self._context.shell.dry_run:
            print(f"would create {folder}")
            return 0
        (spec.folder / "COLCON_IGNORE").unlink(missing_ok=True)
        TEMPLATES[args.type](spec).create()
        TestRunnerManifest(self._context.path("runner_manifest")).add(args.package)
        suites = [path for path in (spec.unit, spec.ros2) if path.is_dir()]
        Formatter(self._context.repo).tidy(spec.folder, *suites)
        made = ", ".join(str(path.relative_to(self._context.repo)) for path in suites)
        print(f"created {folder}, tests in {made}")
        return 0

    def _spec(self, args):
        context, where = self._context, (args.group, args.package)
        tests = context.path("tests")
        return PackageSpec(
            name=args.package,
            description=args.desc,
            owner=args.owner,
            licence=context.settings.create.license,
            email=context.settings.create.maintainer_email,
            folder=context.path("source").joinpath(*where),
            unit=tests.joinpath("unit", *where),
            ros2=tests.joinpath("ros2", *where),
        )
