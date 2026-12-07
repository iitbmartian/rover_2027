"""Build C and C++ sources into a shared library for the PC."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent


def require(available, message, switch):
    """Skip when something is not there. With <switch>=1, as in CI, that is a failure."""
    import pytest  # here: the repository rules import this package without pytest

    if available:
        return
    if os.environ.get(switch) == "1":
        pytest.fail(f"{message}, and {switch}=1")
    pytest.skip(message)


def shared_library(name, sources, includes):
    linux = sys.platform == "linux" and shutil.which("g++") and shutil.which("gcc")
    require(linux, "no Linux gcc and g++", "BOARD_BUILD_REQUIRED")
    out = Path(tempfile.mkdtemp(prefix="board_"))
    flags = ["-fPIC", "-Wall", "-Werror", *(f"-I{path}" for path in includes)]
    objects = []
    for index, source in enumerate(map(Path, sources)):
        plain_c = source.suffix == ".c"
        compiler = ["gcc", "-std=c11"] if plain_c else ["g++", "-std=c++17"]
        objects.append(out / f"{index}_{source.stem}.o")
        _run([*compiler, *flags, "-c", source, "-o", objects[-1]])
    library = out / f"lib{name}.so"
    _run(["g++", "-shared", *objects, "-o", library])
    return library


def _run(command):
    done = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    if done.returncode:
        raise RuntimeError(f"{' '.join(map(str, command))}\n{done.stderr}")
