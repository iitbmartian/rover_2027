"""The packages of the source tree and the test suites that belong to them."""

import sys
import xml.etree.ElementTree as ET


class SourcePackages:
    def __init__(self, source, tests):
        self._source = source
        self._tests = tests

    def folders(self) -> dict:
        """Name of every package in src and at the repository root -> its folder."""
        found = {}
        rooted = self._source.parent.glob("*/package.xml")
        for xml in (*self._source.glob("**/package.xml"), *rooted):
            if not (xml.parent / "COLCON_IGNORE").exists():
                found[ET.parse(xml).getroot().findtext("name").strip()] = xml.parent
        return found

    def require(self, names):
        """Stop on a name that no package has."""
        unknown = sorted(set(names) - set(self.folders()))
        if unknown:
            sys.exit(f"unknown package: {', '.join(unknown)}. See `colcon list --names-only`")

    def suite(self, layer, name):
        folder = self.folders()[name]
        bases = (self._tests, self._source, self._source.parent)
        base = next(b for b in bases if b in folder.parents)
        return self._tests / layer / folder.relative_to(base)

    def with_cpp_tests(self, names, layers) -> list:
        """The named packages with a suite that has a CMakeLists.txt, so it holds gtests."""
        return sorted(
            n for n in names if any((self.suite(x, n) / "CMakeLists.txt").exists() for x in layers)
        )

    def with_tests(self, layer) -> list:
        return sorted(n for n in self.folders() if any(self.suite(layer, n).glob("**/test_*.py")))

    def files(self, names, layers) -> list:
        """Files of the packages and of their suites."""
        roots = [self.folders()[n] for n in names]
        roots += [self.suite(layer, n) for n in names for layer in layers]
        found = (p for root in roots for p in root.rglob("*"))
        return sorted(p for p in found if p.is_file() and p.suffix != ".pyc")
