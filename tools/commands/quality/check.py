"""rover check: style hooks and repository rules."""

import shutil
from pathlib import Path

from ..base import Command


class Hooks:
    """The pre-commit program."""

    def __init__(self, name):
        self._name = name

    @property
    def name(self) -> str:
        return self._name

    @property
    def found(self):
        """Its path, or None when it is not installed."""
        local = Path.home() / ".local" / "bin" / self._name
        return shutil.which(self._name) or (str(local) if local.exists() else None)


class CheckCommand(Command):
    name = "check"
    group = "Quality"
    usage = "check [--rules]"
    description = "style hooks and repository rules; --rules for the rules alone"
    summary = "style hooks and repository rules"
    see_also = ("test", "build")
    form_examples = {usage: ("rover check", "rover check --rules")}

    def arguments(self, parser):
        parser.add_argument("--rules", action="store_true", help="repository rules only")

    def run(self, args) -> int:
        return self.check(hooks=not args.rules)

    def check(self, hooks=True, files=()) -> int:
        """files: what the hooks look at, all when empty. The rules cover the whole repository."""
        failed = self._run_hooks(files) if hooks else []
        context = self._context
        for rule in context.settings.check.rules:
            script = context.path("lint") / f"{rule}.py"
            if context.shell.run([context.python, script], check=False):
                failed.append(rule)
        for item in failed:
            print(f"failed: {item}")
        return 1 if failed else 0

    def _run_hooks(self, files) -> list:
        hooks = Hooks(self._context.settings.check.hooks)
        if hooks.found is None and not self._context.shell.dry_run:
            return [f"{hooks.name} is not installed, run tools/rover setup"]
        scope = ["--files", *files] if files else ["--all-files"]
        if self._context.shell.run([hooks.found or hooks.name, "run", *scope], check=False):
            return [f"{hooks.name}: it fixes most files itself, add them and run this again"]
        return []
