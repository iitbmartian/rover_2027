"""A Python package with no node: logic.py and its unit test."""

from .base import Template, write

LOGIC = '''
"""Pure logic with no rclpy import, so it is unit tested without ROS."""


def scale(value: float, gain: float) -> float:
    return value * gain
'''


class LibraryTemplate(Template):
    summary = "plain Python code with no node"
    build_type = "ament_python"

    def _tools(self) -> str:
        return ""

    def files(self):
        name, folder = self._spec.name, self._spec.folder
        write(folder / "setup.py", self._setup_py())
        scripts = f"$base/lib/{name}\n"
        config = f"[develop]\nscript_dir={scripts}[install]\ninstall_scripts={scripts}"
        write(folder / "setup.cfg", config)
        write(folder / "resource" / name, "")
        write(folder / name / "__init__.py", "")
        write(folder / name / "logic.py", LOGIC)
        write(
            self._spec.unit / "test_logic.py",
            f"""
import pytest

from {name}.logic import scale

pytestmark = pytest.mark.unit


def test_scale():
    assert scale(2.0, 3.0) == 6.0
""",
        )

    def _data(self) -> tuple:
        """(files in share, further data_files lines, entry_points line)."""
        return '"package.xml"', "", ""

    def _setup_py(self) -> str:
        name = self._spec.name
        share, launch, entry = self._data()
        return f"""
from setuptools import find_packages, setup

package_name = "{name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, [{share}]),
{launch}    ],
    install_requires=["setuptools"],
    zip_safe=True,
{entry})
"""
