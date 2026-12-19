"""rover topics, nodes, graph: the shortcuts of config.yaml."""

from .passthrough import Ros2Command


class ShortcutCommand(Ros2Command):
    """One entry of settings.shortcuts. Further words are added to the ros2 command."""

    def __init__(self, context, name):
        super().__init__(context)
        self.name = self.usage = name
        self.description = f"ros2 {' '.join(context.settings.shortcuts.commands[name])}"
        self.summary = self.description  # not the summary of `rover ros2`

    def run(self, args) -> int:
        return self.ros2([*self._context.settings.shortcuts.commands[self.name], *args.words])
