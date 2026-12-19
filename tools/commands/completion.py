"""rover completion: the bash tab completion of the rover command."""

from .base import Command
from .quality.packages import SourcePackages

SCRIPT = """\
# bash tab completion of the rover command, from `rover completion`
_rover() {{
  local cur=${{COMP_WORDS[COMP_CWORD]}} first=1 words=""
  [ "${{COMP_WORDS[1]}}" = --dry-run ] && first=2
  if [ "$COMP_CWORD" -le "$first" ]; then
    words="--dry-run {commands}"
  else
    case ${{COMP_WORDS[first]}} in
{cases}
    esac
  fi
  mapfile -t COMPREPLY < <(compgen -W "$words" -- "$cur")
}}
complete -o default -F _rover rover"""


class CompletionCommand(Command):
    """Prints a bash script that completes commands, stages, options, launch names and packages.

    Example, in ~/.bashrc:
        eval "$(rover completion)"
    """

    name = "completion"
    group = "Help"
    description = 'bash tab completion; add `eval "$(rover completion)"` to ~/.bashrc'
    on_host = True
    summary = "bash tab completion"

    def __init__(self, context, index):
        super().__init__(context)
        self._index = index

    def run(self, args) -> int:
        print(self.script())
        return 0

    def script(self) -> str:
        commands = self._index.commands
        packages = list(self._packages())
        cases = []
        for name, command in commands.items():
            words = command.completions
            if any("package" in usage for usage, _ in command.forms):
                words = words + packages
            if words:
                cases.append(f'      {name}) words="{" ".join(words)}" ;;')
        return SCRIPT.format(commands=" ".join(commands), cases="\n".join(cases))

    def _packages(self):
        source, tests = self._context.path("source"), self._context.path("tests")
        return sorted(SourcePackages(source, tests).folders())
