"""Where the tests of a package live. Used by the repository tools.

The tests of src/<group>/<package> are in src/tests/<group>/<package>. The localisation packages sit
one folder deeper, in src/autonomy/rover_localisation, and keep their suites in
src/tests/autonomy/<package>. Their simulator tests are the exception to all of this: they compare
the filters and live in localisation_testing/sim.
"""

from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
TESTS = SRC / "tests"
LOCALISATION = SRC / "autonomy" / "rover_localisation"
LOCALISATION_TESTING = "localisation_testing"
LOCALISATION_SIM = LOCALISATION / LOCALISATION_TESTING / "sim"


def is_localisation(pkg):
    """True for a package folder below rover_localisation."""
    return LOCALISATION in pkg.parents


def suite_of(pkg):
    """The folder holding the tests of the package in folder `pkg`."""
    if is_localisation(pkg):
        return TESTS / "autonomy" / pkg.name
    return TESTS / pkg.relative_to(SRC)
