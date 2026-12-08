"""rover test coverage: record the layers, then judge the merged numbers."""

import shutil


class Coverage:
    def __init__(self, context):
        self._context = context

    def run(self, names) -> int:
        context, settings = self._context, self._context.settings.test
        data = context.path("results") / "coverage"
        if not context.shell.dry_run:
            shutil.rmtree(data, ignore_errors=True)  # data of earlier runs would count
        select = ["--packages", *names] if names else []
        script = context.path("run_layer")
        codes = [
            context.ros.run([context.python, script, layer, *select, "--cov"], check=False)
            for layer in settings.coverage_layers
        ]
        judge = [context.python, context.path("coverage_check"), data]
        judge += ["--base", settings.coverage_base, *(["--packages", *names] if names else [])]
        codes.append(context.ros.run(judge, check=False))
        return 1 if any(codes) else 0
