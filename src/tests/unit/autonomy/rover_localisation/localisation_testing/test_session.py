"""A session runs its cases as programs: results, a failing one, cancelling."""

import json
import sys
import threading
from pathlib import Path

import pytest
import yaml
from localisation_results import result
from localisation_testing.plan import Selection, make_plan
from localisation_testing.session import Session, case_command, run_environment

pytestmark = pytest.mark.unit

SELECTION = Selection(("ekf", "ukf"), ("empty_world",), ("wheels", "wheels_imu"))

# stands in for run_case: writes the result of the case, fails for wheels_imu, or waits
PROGRAM = """
import json, sys, time
from pathlib import Path
mode, out, name, data = sys.argv[1:]
print("STAGE driving", flush=True)
if mode == "wait":
    try:
        time.sleep(60)
    except KeyboardInterrupt:
        Path(out, "cleaned").write_text(name)
        sys.exit(130)
if "wheels_imu" in name:
    sys.exit("the simulator died")
Path(out, name + ".json").write_text(data)
"""


def command(mode):
    def build(case, selection, out):
        data = json.dumps(result(case.setup))
        return [sys.executable, "-c", PROGRAM, mode, str(out), case.name, data]

    return build


def test_a_case_command_names_everything_chosen():
    case = make_plan(SELECTION)[0]
    built = case_command(case, Selection(("ekf", "ukf"), gui=True), "/tmp/x")
    assert built[-1] == "--gui" and built[built.index("--algorithm") + 1] == "ekf"
    assert built[built.index("--world") + 1] == "empty_world"
    assert built[built.index("--simulator") + 1] == "gazebo"
    unity = Selection(("ekf",), ("mars_1",), ("wheels",), simulator="unity")
    command = case_command(make_plan(unity)[0], unity, "/tmp/x")
    assert command[command.index("--simulator") + 1] == "unity"


def test_the_wheel_input_goes_to_the_case():
    case = make_plan(SELECTION)[0]
    assert case_command(case, SELECTION, "/tmp/x")[-2:] == ["--wheel-input", "individual_wheels"]
    both = ("individual_wheels", "wheel_odometry")
    chosen = Selection(("ekf",), ("empty_world",), ("wheels",), wheel_inputs=both)
    modes = [
        (lambda b: b[b.index("--wheel-input") + 1])(case_command(c, chosen, "/tmp/x"))
        for c in make_plan(chosen)
    ]
    assert modes == list(both)


def test_the_runs_stay_on_this_machine():
    env = run_environment(42)
    assert env["ROS_DOMAIN_ID"] == "42" and env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"


def test_a_failing_case_does_not_stop_the_others_and_all_are_reported(tmp_path):
    session = Session(make_plan(SELECTION), SELECTION, tmp_path, command("run"))
    told = []
    paths = session.run(lambda kind, value: told.append((kind, value)))
    assert [("error" in r) for r in session.results] == [False, True]
    assert "the simulator died" in session.results[1]["error"]
    assert [k for k, _ in told].count("case") == 2 and told[-1][0] == "report"
    assert paths["report.pdf"].exists()
    assert (tmp_path / "runs" / "empty_world_wheels_r1.json").exists()
    assert (tmp_path / "runs" / "empty_world_wheels_r1_base.yaml").exists()


def test_every_run_gets_a_base_file_with_the_noise_of_the_session(tmp_path):
    selection = Selection(
        ("ekf",), ("empty_world",), ("wheels",), noise=(("gps_horizontal", "0.7"),)
    )
    cases = make_plan(selection)
    built = case_command(cases[0], selection, tmp_path / "runs")
    base = Path(built[built.index("--base-config") + 1])
    Session(cases, selection, tmp_path, command("run")).run()
    written = yaml.safe_load(base.read_text())
    assert written["gps"]["horizontal_stddev"] == 0.7


@pytest.mark.limit(60)
def test_cancelling_lets_the_case_clean_up_and_runs_no_more(tmp_path):
    session = Session(make_plan(SELECTION), SELECTION, tmp_path, command("wait"))
    running = threading.Event()

    def tell(kind, value):
        if kind == "line":
            running.set()

    thread = threading.Thread(target=session.run, args=(tell,))
    thread.start()
    assert running.wait(20)
    session.cancel()
    session.cancel()
    thread.join(20)
    assert not thread.is_alive()
    assert (tmp_path / "runs" / "cleaned").read_text() == "empty_world_wheels_r1"
    assert session.results == [] and (tmp_path / "report.pdf").exists()


def test_a_session_cancelled_before_it_starts_runs_nothing(tmp_path):
    session = Session(make_plan(SELECTION), SELECTION, tmp_path, command("run"))
    session.cancel()
    session.run()
    assert session.results == []
