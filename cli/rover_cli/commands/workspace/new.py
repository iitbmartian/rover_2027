"""rover new: create a package with its tests."""

import argparse

from ..base import Command


class NewCommand(Command):
    name = "new"
    help = "create a package: new <group> <name>"
    on_host = True  # the files it writes belong in the checkout

    def arguments(self, parser):
        parser.add_argument("rest", nargs=argparse.REMAINDER)

    def run(self, args) -> int:
        script = self._context.path("new_package")
        return self._context.shell.run([self._context.python, script, *args.rest])
