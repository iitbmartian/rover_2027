#!/usr/bin/env python3
"""Compile imported firmware projects and run their host tests. Part of stage 3 of CI.

usage: project_build.py [--projects "all" | "stm32/Blackpill_LB_Node esp32/power_box"]

Imported projects are the folders firmware/<chip>/imported.txt lists: they have no board.yaml, so
the board tests skip them. Here an STM32 project is compiled with arm-none-eabi-gcc and its
*_host_test.c and *_offline_test.c files are built with gcc and run; an ESP32 project is compiled
with arduino-cli. Warnings are counted, errors fail. A missing compiler is a failure when
BOARD_BUILD_REQUIRED=1, as CI sets it.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

from board_runner import say
from run_layer import REPO

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "support" / "boards"))
from board_tests.manifest import Catalogue

CHIPS = ("stm32", "esp32")
PARTS = {
    "STM32F401CC": "STM32F401xC",
    "STM32F401CE": "STM32F401xE",
    "STM32F411CE": "STM32F411xE",
    "STM32F446RE": "STM32F446xx",
}
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
COMPILE = [
    "--specs=nano.specs",
    "-DUSE_HAL_DRIVER",
    "-Os",
    "-ffunction-sections",
    "-fdata-sections",
    "-Wall",
    "-std=gnu11",
]
LINK = ["--specs=nano.specs", "--specs=nosys.specs", "-Wl,--gc-sections"]
INCLUDES = (
    "Core/Inc",
    "Drivers/STM32F4xx_HAL_Driver/Inc",
    "Drivers/STM32F4xx_HAL_Driver/Inc/Legacy",
    "Drivers/CMSIS/Device/ST/STM32F4xx/Include",
    "Drivers/CMSIS/Include",
)
# the board of the power box, with the Huge APP partition: Wi-Fi and BLE overflow the default 1.2 MB
ARDUINO = [
    "arduino-cli",
    "compile",
    "--fqbn",
    "esp32:esp32:esp32doit-devkit-v1",
    "--build-property",
    "build.partitions=huge_app",
    "--build-property",
    "upload.maximum_size=3145728",
    "--warnings",
    "default",
]
TEST_ENDINGS = ("_host_test", "_offline_test")
TAIL = 30
HEADER = "| project | build | warnings | host tests | result |"
NONE_SELECTED = "firmware projects: none selected"


@dataclass(frozen=True)
class ImportedProject:
    """One imported project folder, such as stm32/Blackpill_LB_Node."""

    chip: str
    folder: Path

    @property
    def name(self):
        return f"{self.chip}/{self.folder.name}"

    @classmethod
    def of_repository(cls, root, projects):
        """The projects named, or every one imported.txt lists. Deleted folders are left out."""
        firmware = root / "firmware"
        if projects.strip() == "all":
            named = Catalogue.of_repository(root).projects()
        else:
            named = [tuple(item.split("/", 1)) for item in projects.split()]
        found = [cls(chip, firmware / chip / name) for chip, name in named]
        return [project for project in found if project.folder.is_dir()]


@dataclass(frozen=True)
class Stm32Build:
    """The compile and link commands of one STM32CubeMX project."""

    folder: Path
    sources: tuple
    includes: tuple
    linker: Path
    define: str

    @classmethod
    def of_folder(cls, folder):
        sources = (
            sorted((folder / "Core" / "Src").glob("*.c"))
            + sorted((folder / "Drivers" / "STM32F4xx_HAL_Driver" / "Src").glob("*.c"))
            + sorted((folder / "Core" / "Startup").glob("*.s"))
        )
        includes = tuple(folder / i for i in INCLUDES if (folder / i).is_dir())
        linker = cls._linker(folder)
        return cls(folder, tuple(sources), includes, linker, cls._define(linker))

    @staticmethod
    def _linker(folder):
        scripts = sorted(folder.glob("*_FLASH.ld"))
        if len(scripts) != 1:
            found = len(scripts)
            raise ValueError(f"{folder}: expected one *_FLASH.ld linker script, found {found}")
        return scripts[0]

    @staticmethod
    def _define(linker):
        part = linker.name[:11].upper()
        if part not in PARTS:
            raise ValueError(f"{linker.name}: unknown part {part}, known: {', '.join(PARTS)}")
        return PARTS[part]

    def commands(self, out):
        flags = ["arm-none-eabi-gcc", *CPU, f"-D{self.define}", *COMPILE]
        flags += [f"-I{i}" for i in self.includes]
        objects, commands = [], []
        for index, source in enumerate(self.sources):
            target = out / f"{index}_{source.stem}.o"
            language = ["-x", "assembler-with-cpp"] if source.suffix == ".s" else []
            commands.append([*flags, *language, "-c", str(source), "-o", str(target)])
            objects.append(str(target))
        name = self.folder.name
        link = ["arm-none-eabi-gcc", *CPU, f"-T{self.linker}", *LINK, f"-Wl,-Map={out / name}.map"]
        link += [*objects, "-lm", "-o", str(out / f"{name}.elf")]
        return [*commands, link]


@dataclass(frozen=True)
class HostTests:
    """The host test files at a project's root, each built with gcc with its module and run."""

    folder: Path
    tests: tuple

    @classmethod
    def of_folder(cls, folder):
        files = [f for f in sorted(folder.glob("*_test.c")) if f.stem.endswith(TEST_ENDINGS)]
        return cls(folder, tuple(files))

    def commands(self, out):
        commands = []
        for test in self.tests:
            binary = str(out / test.stem)
            build = ["gcc", "-std=c11", "-Wall", "-Wextra", f"-I{self.folder / 'Core' / 'Inc'}"]
            build += [str(test), *self._module(test), "-lm", "-o", binary]
            commands += [build, [binary]]
        return commands

    def _module(self, test):
        module = test.stem
        for ending in TEST_ENDINGS:
            module = module.removesuffix(ending)
        source = self.folder / "Core" / "Src" / f"{module}.c"
        return [str(source)] if source.is_file() else []


@dataclass(frozen=True)
class Esp32Build:
    """The arduino-cli compile of one ESP32 sketch folder."""

    folder: Path

    def commands(self, out):
        return [[*ARDUINO, str(self.folder)]]


@dataclass(frozen=True)
class Outcome:
    """One row of the summary table, and the error lines behind it."""

    project: str
    build: str
    warnings: int
    host_tests: str
    failed: bool
    errors: tuple = ()

    @property
    def row(self):
        result = "FAILED" if self.failed else "ok"
        return f"| {self.project} | {self.build} | {self.warnings} | {self.host_tests} | {result} |"


def run_command(command):
    return subprocess.run(command, capture_output=True, text=True)


class ProjectRunner:
    """Builds each project with an injected command runner and reports a table."""

    def __init__(self, runner=run_command, out=None):
        self._runner = runner
        self._out = Path(out) if out else Path(tempfile.mkdtemp(prefix="project_build_"))

    def run(self, projects):
        if not projects:
            say(NONE_SELECTED)
            return 0
        outcomes = [self._project(p) for p in projects]
        lines = ["### firmware projects", "", HEADER, "|---|---|---|---|---|"]
        lines += [o.row for o in outcomes]
        say("\n".join(lines))
        for outcome in (o for o in outcomes if o.errors):
            # one annotation per project; the compiler's own lines follow as plain log
            print(f"::error title={outcome.project}::{outcome.errors[0]}")
            print("\n".join(outcome.errors[1:]))
        return 1 if any(o.failed for o in outcomes) else 0

    def _project(self, project):
        if project.chip not in CHIPS:
            return Outcome(project.name, f"unknown chip {project.chip}", 0, "-", True)
        try:
            build, tests = self._steps(project)
        except ValueError as error:
            return Outcome(project.name, "error", 0, "-", True, (str(error),))
        missing = self._missing_tool(build + tests)
        if missing:
            required = os.environ.get("BOARD_BUILD_REQUIRED") == "1"
            return Outcome(project.name, f"skipped: no {missing}", 0, "-", required)
        out = self._out / project.chip / project.folder.name
        out.mkdir(parents=True, exist_ok=True)
        built, warnings, errors = self._commands(build)
        if not built:
            return Outcome(project.name, "error", warnings, "-", True, errors)
        tested, more, errors = self._commands(tests)
        host = "none" if not tests else ("ok" if tested else "FAILED")
        return Outcome(project.name, "ok", warnings + more, host, not tested, errors)

    def _steps(self, project):
        out = self._out / project.chip / project.folder.name
        if project.chip == "esp32":
            return Esp32Build(project.folder).commands(out), []
        build = Stm32Build.of_folder(project.folder).commands(out)
        return build, HostTests.of_folder(project.folder).commands(out)

    @staticmethod
    def _missing_tool(commands):
        tools = dict.fromkeys(c[0] for c in commands if not Path(c[0]).is_absolute())
        return next((tool for tool in tools if shutil.which(tool) is None), None)

    def _commands(self, commands):
        """Run in order and stop at the first failure: (all passed, warnings, error tail)."""
        warnings = 0
        for command in commands:
            result = self._runner(command)
            stderr = result.stderr or ""
            warnings += sum("warning:" in line for line in stderr.splitlines())
            if result.returncode != 0:
                text = (stderr + (result.stdout or "")).splitlines()
                return False, warnings, (" ".join(command[:2]), *text[-TAIL:])
        return True, warnings, ()


def main():
    ap = argparse.ArgumentParser(description="Compile imported firmware projects, run host tests.")
    ap.add_argument("--projects", default="all")
    a = ap.parse_args()
    return ProjectRunner().run(ImportedProject.of_repository(REPO, a.projects))


if __name__ == "__main__":
    sys.exit(main())
