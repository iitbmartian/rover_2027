"""What every package type shares: its package.xml and README."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class PackageSpec:
    """The package to create and the folders its files go to."""

    name: str
    description: str
    owner: str
    licence: str
    email: str
    folder: Path  # src/<group>/<name>
    unit: Path  # src/tests/unit/<group>/<name>
    ros2: Path  # src/tests/ros2/<group>/<name>


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text.lstrip("\n"))


class Template(ABC):
    """One package type.

    Example:
        >>> LibraryTemplate(spec).create()
    """

    summary = ""
    build_type = "ament_cmake"
    depends = ()
    exec_depends = ()

    def __init__(self, spec: PackageSpec):
        self._spec = spec

    def create(self):
        write(self._spec.folder / "package.xml", self._package_xml())
        write(self._spec.folder / "README.md", self._readme())
        self.files()

    @abstractmethod
    def files(self):
        """Write the sources and the tests of this type."""

    def _tools(self) -> str:
        return "  <buildtool_depend>ament_cmake</buildtool_depend>\n"

    def _dependencies(self) -> str:
        lines = "\n".join(f"  <depend>{d}</depend>" for d in self.depends)
        return lines + "".join(f"\n  <exec_depend>{d}</exec_depend>" for d in self.exec_depends)

    def _package_xml(self) -> str:
        spec = self._spec
        return f"""
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{spec.name}</name>
  <version>0.1.0</version>
  <description>{spec.description}</description>
  <maintainer email="{spec.email}">{spec.owner}</maintainer>
  <license>{spec.licence}</license>
{self._tools()}{self._dependencies()}
  <export>
    <build_type>{self.build_type}</build_type>
  </export>
</package>
"""

    def _readme(self) -> str:
        spec = self._spec
        return f"""
# {spec.name}

{spec.description}

## Run

```bash
rover build {spec.name}
rover test {spec.name}
```

## Interfaces

Topics are listed in `contract.yaml`. Delete this section if there is none.

## Parameters

Name, default, unit and meaning of what an operator may change. Delete if none.
"""
