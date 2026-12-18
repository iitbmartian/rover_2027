"""rover params: the values of the YAML files on the running nodes, with no restart."""

from ..base import Command


class ParamsCommand(Command):
    """Sends saved YAML values to the running nodes. `rover up` does the same by itself.

    Example: rover params watch; rover params diff; rover params apply --target gazebo
    """

    name = "params"
    group = "Robot"
    usage = "params watch|apply|diff|save [--target real|gazebo|unity|mock]"
    description = (
        "YAML values on the running nodes: at every save or once, compared, or written back"
    )
    passthrough = True
    summary = "YAML values on the running nodes"
    see_also = ("up", "status")

    def run(self, args) -> int:
        script = self._context.repo / self._context.settings.params.script
        return self._context.ros.run(["python3", script, *args.words])
