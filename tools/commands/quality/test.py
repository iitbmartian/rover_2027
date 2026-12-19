"""rover test: all tests, one stage, or the tests of some packages."""

import sys

from ..base import Command
from .check import CheckCommand
from .coverage import Coverage
from .packages import SourcePackages
from .report import SimRun

STAGES = ("lint", "unit", "ros2", "sim", "coverage")


class TestCommand(Command):
    name = "test"
    trailing = "targets"
    see_also = ("build", "check")
    summaries = {
        "test [package ...]": "all tests, or those of some packages",
        "test sim --report": "simulator tests and a report",
    }
    form_examples = {
        "test [package ...]": ("rover test rover_arm",),
        f"test {'|'.join(STAGES)} [package ...]": ("rover test unit rover_arm",),
        "test --layer <layer> [package ...]": ("rover test --layer unit",),
        "test sim --report": ("rover test sim --report",),
    }
    group = "Quality"
    usage = "test [stage] [package ...]"
    description = "all tests, one stage, or the tests of packages"

    @property
    def forms(self) -> tuple:
        return (
            ("test [package ...]", "all tests, or the tests of the named packages"),
            (f"test {'|'.join(STAGES)} [package ...]", "one stage"),
            ("test --layer <layer> [package ...]", "the Python tests of one layer"),
            ("test sim --report", "simulator tests and a report for the pull request"),
        )

    def arguments(self, parser):
        parser.add_argument("targets", nargs="*", help="a stage, then packages; none: all")
        parser.add_argument("--layer", choices=self._context.settings.test.layers)
        parser.add_argument("--cov", action="store_true", help="record coverage")
        parser.add_argument("--report", action="store_true", help="sim: write the report")

    def run(self, args) -> int:
        names = list(args.targets)
        stage = names.pop(0) if not args.layer and names and names[0] in STAGES else None
        packages = SourcePackages(self._context.path("source"), self._context.path("tests"))
        packages.require(names)
        select = ["--packages", *names] if names else []
        select += ["--cov"] if args.cov else []
        if args.report:
            if "sim" not in (stage, args.layer):
                sys.exit("--report belongs to the sim stage: rover test sim --report")
            return SimRun(self._context, packages).run(names, select)
        if args.layer:
            return self._layer(args.layer, select)
        if stage:
            return self._stage(stage, names, select, packages)
        if names:
            return self._packages(names, select, packages)
        return self._all(args.extra)

    def _layer(self, layer, select, check=True) -> int:
        script = self._context.path("run_layer")
        return self._context.ros.run(
            [self._context.python, script, layer, *select], check=check, timed=True
        )

    def _gtest(self, layer, names) -> int:
        command = [self._context.python, self._context.path("gtest"), layer]
        command += ["--packages", *names] if names else []
        return self._context.ros.run(command, check=False, timed=True)

    def _stage(self, stage, names, select, packages) -> int:
        settings = self._context.settings.test
        if stage == "lint":
            files = packages.files(names, settings.gtest_layers) if names else []
            return CheckCommand(self._context).check(files=files)
        if stage == "coverage":
            return Coverage(self._context).run(names)
        codes = [self._layer(stage, select, check=False)]
        if stage in settings.gtest_layers:
            codes.append(self._gtest(stage, names))
        return 1 if any(codes) else 0

    def _packages(self, names, select, packages) -> int:
        settings = self._context.settings.test
        codes = [self._layer(layer, select, check=False) for layer in settings.package_layers]
        cpp = packages.with_cpp_tests(names, settings.gtest_layers)
        if cpp:
            print(f"C++ gtests of {', '.join(cpp)}", flush=True)
            codes += [self._gtest(layer, cpp) for layer in settings.gtest_layers]
        else:
            print("no C++ gtests in these packages, only the pytest layers ran")
        return 1 if any(codes) else 0

    def _all(self, extra) -> int:
        default = ["--packages-select", *self._context.settings.test.colcon_packages]
        chosen = [] if "--packages-select" in extra else default
        self._context.ros.run(["colcon", "test", *chosen, *extra], timed=True)
        return self._context.ros.run(["colcon", "test-result", "--verbose"])
