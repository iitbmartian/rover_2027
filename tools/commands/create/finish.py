"""What follows the new files: the test runner learns the package, and ruff tidies them."""

import shutil
import subprocess


class TestRunnerManifest:
    """The test_depend lines of rover_tests/package.xml, which keep the packages sorted."""

    def __init__(self, path):
        self._path = path

    def add(self, name):
        lines = self._path.read_text().splitlines()
        start = next(i for i, line in enumerate(lines) if "<!-- One line per package" in line) + 1
        end = next(i for i, line in enumerate(lines) if "ament_cmake_gtest" in line)
        block = sorted(set(lines[start:end]) | {f"  <test_depend>{name}</test_depend>"})
        self._path.write_text("\n".join(lines[:start] + block + lines[end:]) + "\n")


class Formatter:
    """Sorts imports and formats like pre-commit does, so the new files are clean."""

    def __init__(self, repo):
        self._repo = repo

    def tidy(self, *folders):
        ruff = shutil.which("ruff")
        if ruff is None:
            print("ruff not found, run: pre-commit run --all-files")
            return
        paths = [str(folder) for folder in folders]
        check = [ruff, "check", "--fix", "--quiet", "--select", "I,F", *paths]
        subprocess.run(check, cwd=self._repo)
        subprocess.run([ruff, "format", "--quiet", *paths], cwd=self._repo)
