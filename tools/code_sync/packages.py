"""Which packages a change makes it necessary to build, and the command that builds them."""

import re
import shlex
from dataclasses import dataclass
from pathlib import Path

LIVE_SUFFIXES = set(".py .yaml .yml .json .md .txt .rviz .urdf .xacro .sdf .csv".split())
ALWAYS_BUILD = {"setup.py", "setup.cfg", "CMakeLists.txt", "package.xml"}
DEPENDENTS_PARTS = {"msg", "srv", "action", "include"}
DEPENDENTS_FILES = {"package.xml", "CMakeLists.txt"}
OUTSIDE_PACKAGES = {"configs": "rover_configs"}  # folders installed by a package elsewhere
SKIP = {"rover_tests"}  # never built on the rover
ROS = "/opt/ros/jazzy/setup.bash"


@dataclass(frozen=True)
class Build:
    """The packages of one build."""

    every: bool = False
    packages: tuple = ()
    dependents: tuple = ()  # those whose dependents are built too
    removed: tuple = ()  # those that lost a file: the old build folder still points at it

    def __bool__(self):
        return self.every or bool(self.packages)

    @property
    def told(self) -> str:
        if self.every:
            return "all"
        more = f" and what depends on {', '.join(self.dependents)}" if self.dependents else ""
        return ", ".join(self.packages) + more

    def script(self, folder) -> str:
        """Bash that builds in this folder (a word of the shell) and prints the last lines."""
        chosen = " ".join(f"--packages-skip {p}" for p in sorted(SKIP))
        if not self.every:
            above = " ".join(self.dependents)
            skipped = "|".join(sorted(SKIP))
            names = f"colcon list --names-only --packages-above {above} | grep -vxE '{skipped}'"
            chosen = " ".join(self.packages) + (f" $({names})" if above else "")
            chosen = f"--packages-select {chosen}"
        clean = "".join(f"rm -rf build/{p} install/{p} && " for p in self.removed)
        return (
            # pipefail: a failed build is a failure here too, not the success of tail
            f"set -o pipefail; cd {folder} && {clean}"
            f"{{ [ ! -f {shlex.quote(ROS)} ] || source {shlex.quote(ROS)}; }} && "
            "colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF "
            f"--event-handlers console_cohesion- status- {chosen} 2>&1 | tail -15"
        )


class PackagePlan:
    """An edited Python, YAML or launch file is live through the links of --symlink-install; other
    changes need a build.

    Example:
        >>> PackagePlan(repo).build([("changed", "src/common/rover_x/src/x.cpp")]).packages
        ('rover_x',)
    """

    def __init__(self, root):
        self._root = Path(root)

    def package_of(self, path):
        """(package name, path inside the package) or None for files outside every package."""
        parts = Path(path).parts
        if parts and parts[0] in OUTSIDE_PACKAGES:
            return OUTSIDE_PACKAGES[parts[0]], Path(*parts[1:])
        folder = (self._root / path).parent
        while folder != self._root and self._root in folder.parents:
            manifest = folder / "package.xml"
            if manifest.exists():
                name = re.search(r"<name>\s*(\S+)\s*</name>", manifest.read_text())
                found = name.group(1) if name else folder.name
                return found, (self._root / path).relative_to(folder)
            folder = folder.parent
        return None

    def build(self, changes) -> Build:
        """changes: (new, changed or deleted, path)."""
        packages, dependents, removed = set(), set(), set()
        for kind, path in changes:
            found = self.package_of(path)
            if not found or found[0] in SKIP:
                continue
            name, inner = found
            if kind == "deleted":
                removed.add(name)
            edited = kind == "changed" and inner.name not in ALWAYS_BUILD
            if not (edited and inner.suffix in LIVE_SUFFIXES):
                packages.add(name)
            if DEPENDENTS_PARTS & set(inner.parts[:-1]) or inner.name in DEPENDENTS_FILES:
                dependents.add(name)
        return Build(False, *(tuple(sorted(s)) for s in (packages, dependents, removed)))
