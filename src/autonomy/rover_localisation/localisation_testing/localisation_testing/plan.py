"""What was chosen to be tested, turned into the list of runs. No ROS and no GUI here."""

from dataclasses import dataclass

from localisation_testing import noise
from localisation_testing.drive import RADIUS_SCALE
from localisation_testing.filters import ALGORITHMS
from localisation_testing.scenarios import SETTLE, SETUPS, WORLDS, drive_time

QUICK = tuple(sorted(RADIUS_SCALE))  # the scenarios of the comparison without a simulator
MAX_REPEATS = 50
SIM_OVERHEAD = 50.0  # s to start and stop Gazebo and the filters
QUICK_TIME = 80.0  # s of one quick run


@dataclass(frozen=True)
class Selection:
    algorithms: tuple
    worlds: tuple = ()
    setups: tuple = ()
    quick: tuple = ()
    repeats: int = 1
    gui: bool = False  # Gazebo with its window
    noise: tuple = ()  # (field of noise.FIELDS, value) that differ from the base file


@dataclass(frozen=True)
class Case:
    """One run. For a quick run world is "quick" and setup the scenario."""

    kind: str  # "sim" or "quick"
    world: str
    setup: str
    repeat: int

    @property
    def name(self):
        return f"{self.world}_{self.setup}_r{self.repeat}"


def make_plan(selection):
    """The cases of a selection, each repeat going through all of them once before the next."""
    for chosen, known, what in (
        (selection.algorithms, ALGORITHMS, "algorithm"),
        (selection.worlds, WORLDS, "world"),
        (selection.setups, SETUPS, "sensor setup"),
        (selection.quick, QUICK, "quick test"),
    ):
        unknown = [c for c in chosen if c not in known]
        if unknown:
            raise ValueError(f"unknown {what}: {', '.join(unknown)}")
    if not selection.algorithms:
        raise ValueError("choose at least one algorithm")
    if bool(selection.worlds) != bool(selection.setups):
        raise ValueError("a simulator test needs at least one world and one sensor setup")
    if not (selection.worlds or selection.quick):
        raise ValueError("choose worlds with sensor setups, or a quick test")
    if not 1 <= selection.repeats <= MAX_REPEATS:
        raise ValueError(f"repeats must be 1 to {MAX_REPEATS}")
    noise.check(selection.noise)
    cases = []
    for repeat in range(1, selection.repeats + 1):
        cases += [Case("quick", "quick", scenario, repeat) for scenario in selection.quick]
        cases += [Case("sim", w, s, repeat) for w in selection.worlds for s in selection.setups]
    return cases


def estimate_seconds(cases):
    """About how long the cases take, with a simulator that keeps up with real time."""
    return sum(
        QUICK_TIME if c.kind == "quick" else SIM_OVERHEAD + SETTLE + drive_time(c.world)
        for c in cases
    )
