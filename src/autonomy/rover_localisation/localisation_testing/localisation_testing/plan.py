"""What was chosen to be tested, turned into the list of runs. No ROS and no GUI here."""

from dataclasses import dataclass

from rover_localization_base.base_settings import check_wheel_input

from localisation_testing import noise
from localisation_testing.drive import RADIUS_SCALE
from localisation_testing.filters import ALGORITHMS
from localisation_testing.scenarios import SETTLE, SETUPS, drive_time
from localisation_testing.simulators import SIMULATORS

DEFAULT_WHEEL_INPUT = "individual_wheels"
QUICK = tuple(sorted(RADIUS_SCALE))  # the scenarios of the comparison without a simulator
MAX_REPEATS = 50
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
    simulator: str = "gazebo"  # "gazebo" or "unity"
    # and/or "wheel_odometry": each is a run of its own
    wheel_inputs: tuple = ("individual_wheels",)


@dataclass(frozen=True)
class Case:
    """One run. For a quick run world is "quick" and setup the scenario."""

    kind: str  # "sim" or "quick"
    world: str
    setup: str
    repeat: int
    simulator: str = "gazebo"
    wheel_input: str = DEFAULT_WHEEL_INPUT

    @property
    def name(self):
        mode = "" if self.wheel_input == DEFAULT_WHEEL_INPUT else f"_{self.wheel_input}"
        return f"{self.world}_{self.setup}{mode}_r{self.repeat}"


def make_plan(selection):
    """The cases of a selection, each repeat going through all of them once before the next."""
    if selection.simulator not in SIMULATORS:
        raise ValueError(f"unknown simulator: {selection.simulator}")
    for chosen, known, what in (
        (selection.algorithms, ALGORITHMS, "algorithm"),
        (selection.worlds, SIMULATORS[selection.simulator].worlds, "world"),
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
    if not selection.wheel_inputs:
        raise ValueError("choose at least one wheel input")
    for mode in selection.wheel_inputs:
        check_wheel_input(mode, "wheel input")
    noise.check(selection.noise)
    cases = []
    for repeat in range(1, selection.repeats + 1):
        for mode in selection.wheel_inputs:
            cases += [
                Case("quick", "quick", scenario, repeat, wheel_input=mode)
                for scenario in selection.quick
            ]
            cases += [
                Case("sim", w, s, repeat, selection.simulator, mode)
                for w in selection.worlds
                for s in selection.setups
            ]
    return cases


def estimate_seconds(cases):
    """About how long the cases take, with a simulator that keeps up with real time."""
    return sum(
        QUICK_TIME
        if c.kind == "quick"
        else SIMULATORS[c.simulator].startup + SETTLE + drive_time(c.world)
        for c in cases
    )
