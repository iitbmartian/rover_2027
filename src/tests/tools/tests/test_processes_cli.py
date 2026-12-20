"""rover up|down|restart|status|logs: the command line, placement and the dashboard route."""

from pathlib import Path

import pytest

from app.main import App

pytestmark = pytest.mark.unit


@pytest.fixture(autouse=True)
def own_home(tmp_path, monkeypatch):
    """The processes keep pid files, logs and a lock under ~/.rover: a running rover on this
    computer must not change what these tests see."""
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.delenv("ROVER_COMPUTER", raising=False)
    own = tmp_path / ".config" / "rover" / "computers.yaml"
    own.parent.mkdir(parents=True)
    own.write_text("computers: {pi: {address: 10.0.0.2, user: me, checkout: ~/rover}}")
    return own


REPO = Path(__file__).resolve().parents[4]
DASHBOARD = f"python3 {REPO}/tools/pi/rover_up.py"


@pytest.fixture
def dry(capsys):
    """(exit code, printed lines) of a dry run."""

    def run(*argv):
        try:
            code = App(REPO, "posix").run(["--dry-run", *argv])
        except SystemExit as stop:
            code = stop.code
        return code, capsys.readouterr().out.splitlines()

    return run


def commands(lines):
    return [line[2:] for line in lines if line.startswith("$ ")]


def test_up_without_a_process_is_the_dashboard(dry):
    assert commands(dry("up")[1]) == [DASHBOARD]


@pytest.mark.parametrize(
    "words", [["pi@10.0.0.2"], ["--setup"], ["--sim"], ["--sim", "gazebo", "--world", "marsyard"]]
)
def test_up_with_a_pi_or_options_stays_the_dashboard(dry, words):
    assert commands(dry("up", *words)[1]) == [f"{DASHBOARD} {' '.join(words)}"]


def test_up_with_a_process_starts_processes_not_the_dashboard(dry):
    code, lines = dry("up", "boards", "--computer", "pi")
    assert code == 0
    assert commands(lines) == [
        "ros2 launch rover_can_bus can.launch.py",
        "ros2 launch rover_can_boards boards.launch.py boards:=fr,fl,br,bl,wrist,shoulder,"
        "elbow,base,gripper",
    ]


def test_up_from_the_laptop_goes_to_each_computer_over_ssh(dry):
    code, lines = dry("up", "nav", "--computer", "laptop")
    ssh = commands(lines)
    assert code == 0 and len(ssh) == 1  # the Pi runs everything
    assert (
        " me@10.0.0.2 cd ~/rover && tools/rover up can boards joints brake loops drive "
        "localization nav" in ssh[0]
    )
    assert ssh[0].endswith(
        " --here --plain --computer pi --needed=can,boards,joints,brake,loops,drive,localization"
    )


def test_the_far_command_starts_processes_and_not_the_dashboard(dry):
    """What the Pi is sent, run as the Pi runs it."""
    (ssh,) = commands(dry("up", "health", "--computer", "laptop")[1])
    code, lines = dry(*ssh.split("tools/rover ")[1].split())
    assert code == 0
    assert "health.launch.py computer:=pi" in "\n".join(lines) and DASHBOARD not in "\n".join(lines)


def test_up_without_the_address_starts_nothing_and_says_where_it_goes(dry, own_home):
    own_home.unlink()
    code, lines = dry("up", "drive", "--computer", "laptop")
    assert code == 1 and not commands(lines)
    assert "pi has no address" in "\n".join(lines)


def test_down_still_stops_the_rest_when_a_computer_has_no_address(dry, own_home):
    own_home.unlink()
    code, lines = dry("down", "--computer", "laptop")
    assert code == 1 and "pi has no address" in "\n".join(lines)
    assert any(line.startswith("$ stop teleop") for line in lines)


def test_on_the_pi_everything_starts_without_ssh(dry):
    code, lines = dry("up", "drive", "health", "--computer", "pi")
    assert code == 0 and not any("ssh" in line for line in lines)
    assert any("health.launch.py computer:=pi" in line for line in lines)


def test_a_simulator_starts_every_process_here_and_ignores_the_computers(dry):
    code, lines = dry("up", "drive", "--sim", "gazebo", "--computer", "pi")
    assert code == 0
    files = [c.split()[3] for c in commands(lines)]
    assert files == ["teleop.launch.py", "sim.launch.py", "mobility.launch.py"]
    assert "input:=none" in commands(lines)[0]  # the brake alone
    assert not any(c.startswith("ssh") for c in commands(lines))


def test_here_starts_only_the_processes_named(dry):
    code, lines = dry("up", "drive", "--here", "--computer", "nuc")
    assert code == 0 and len(commands(lines)) == 1
    assert "drive_nodes:=swerve_kinematics,wheel_odometry" in commands(lines)[0]


def test_an_unknown_process_is_refused_with_the_known_ones(dry):
    code, lines = dry("up", "engine", "--computer", "pi")
    assert code == 1 and "engine is not a process" in "\n".join(lines)


def test_an_unnamed_computer_is_refused_with_the_fix(dry, monkeypatch):
    monkeypatch.delenv("ROVER_COMPUTER", raising=False)
    monkeypatch.setattr("socket.gethostname", lambda: "somebody")
    code, lines = dry("up", "boards")
    assert code == 1 and "--computer <name> or set ROVER_COMPUTER" in "\n".join(lines)


def test_arguments_go_to_the_launch_of_the_process(dry):
    code, lines = dry("up", "arm", "gain=2", "--here")
    assert code == 0 and commands(lines)[0].endswith(
        "nodes:=arm_mode,arm_joint_control,arm_ik,arm_boards gain:=2"
    )


def test_down_goes_to_the_computer_of_each_process_top_first(dry):
    code, lines = dry("down", "boards", "drive", "--computer", "laptop")
    ssh = commands(lines)
    assert code == 0
    assert len(ssh) == 2
    assert ssh[0].endswith("tools/rover down drive boards --here --plain --computer pi")
    assert ssh[1].endswith(
        "down loops brake joints can --here --plain --computer pi --gone=boards,drive"
    )


def test_down_alone_leaves_what_only_ran_for_it(dry):
    ssh = commands(dry("down", "drive", "--alone", "--computer", "laptop")[1])
    assert len(ssh) == 1 and ssh[0].endswith(" --alone")


def test_the_second_far_command_of_down_is_understood_there(dry):
    second = commands(dry("down", "drive", "--computer", "laptop")[1])[1]
    assert dry(*second.split("tools/rover ")[1].split())[0] == 0


def test_down_on_the_pi_leaves_the_laptop_with_a_note_and_no_error(dry):
    code, lines = dry("down", "--computer", "pi")
    text = "\n".join(lines)
    assert code == 0 and "teleop: not looked at" in text and "no way to reach laptop" in text


def test_arguments_reach_only_the_process_named_on_the_other_computer(dry):
    (ssh,) = commands(dry("up", "arm", "gain=2", "--computer", "laptop")[1])
    code, lines = dry(*ssh.split("tools/rover ")[1].split())
    started = [line for line in commands(lines) if "gain:=2" in line]
    assert code == 0 and len(started) == 1 and "arm_ik" in started[0]


def test_down_without_a_name_stops_every_process_of_the_rover(dry):
    code, lines = dry("down", "--computer", "laptop")
    asked = " ".join(commands(lines))
    assert code == 0, lines
    for process in ("nav", "loops", "drive", "arm", "boards", "can", "health"):
        assert f" {process}" in asked
    assert any(line.startswith("$ stop teleop") for line in lines)
    assert " sim" not in asked


def test_down_here_stops_the_process_named_only(dry):
    code, lines = dry("down", "drive", "--here", "--plain")
    assert code == 0
    assert any(line.startswith("$ stop drive") for line in lines)
    assert not any("loops" in line for line in lines)


def test_restart_stops_then_starts_the_named_processes(dry):
    code, lines = dry("restart", "boards", "--here", "--plain")
    assert code == 0
    shown = commands(lines)
    assert shown[0].startswith("stop boards") and "boards.launch.py" in shown[1]


def test_status_lists_every_process_with_its_computer(dry):
    code, lines = dry("status", "--plain", "--computer", "laptop")
    text = "\n".join(lines)
    assert code == 0 and text.startswith("Rover  laptop  domain 10")
    names = "can boards joints brake loops drive teleop nav camera health"
    for name in names.split():
        assert name in text
    assert "sim " not in text  # the simulator is no process of the rover
    assert "pi" in text and "wheel_controller" not in text


def test_status_verbose_lists_the_nodes(dry):
    assert "wheel_controller" in "\n".join(dry("status", "-v", "--plain")[1])


def test_logs_of_a_remote_process_are_read_there(dry):
    code, lines = dry("logs", "nav", "-f", "--computer", "laptop")
    assert code == 0 and commands(lines)[0].endswith(
        "tools/rover logs nav --here --plain --computer pi -f"
    )


def test_the_index_lists_the_process_commands(dry):
    text = "\n".join(dry("help")[1])
    for usage in ("up <process ...>", "down [process ...]", "restart <process ...>", "status [-v]"):
        assert usage in text


def test_health_on_a_simulator_is_named_after_the_computer_the_laptop_stands_for(dry):
    code, lines = dry("up", "health", "--sim", "gazebo", "--computer", "laptop", "--plain")
    text = "\n".join(lines)
    assert code == 0 and "computer:=pi" in text and "computer:=laptop" not in text


def test_a_launch_argument_after_an_option_replaces_it_in_the_simulator_too(dry):
    code, lines = dry(
        "up", "drive", "--sim", "gazebo", "gui=false", "--computer", "laptop", "--plain"
    )
    text = "\n".join(lines)
    assert code == 0 and "gui:=false" in text and "gui:=true" not in text
    sim = next(line for line in lines if "sim.launch.py" in line)
    assert sim.count(" gui:=") == 1  # teleop_gui is another argument


def test_a_simulator_starts_its_launch_with_its_own_parameters(dry):
    for simulator in ("gazebo", "unity"):
        code, lines = dry("up", "drive", "--sim", simulator, "--computer", "laptop", "--plain")
        brake, sim, mobility = commands(lines)
        assert code == 0
        assert f"configs/mobility/parameters/{simulator}.yaml" in brake
        assert f"sim.launch.py sim:={simulator}" in sim
        assert f"mobility.launch.py parameters:={simulator} " in mobility
        assert "domain:=" not in "\n".join(commands(lines))


def test_unity_has_no_world_or_window_and_gazebo_has_both(dry):
    sim = {}
    for simulator in ("gazebo", "unity"):
        lines = dry("up", "drive", "--sim", simulator, "--computer", "laptop", "--plain")[1]
        sim[simulator] = next(line for line in lines if "sim.launch.py" in line)
    assert "world:=flat.sdf" in sim["gazebo"] and "gui:=true" in sim["gazebo"]
    assert "world:=" not in sim["unity"] and "gui:=" not in sim["unity"]


def test_the_wheel_joints_and_the_description_are_one_launch_on_the_rover(dry):
    code, lines = dry("up", "joints", "--here", "--computer", "pi")
    assert code == 0
    assert commands(lines) == ["ros2 launch rover_bringup joints.launch.py domain:=hardware"]


def test_a_plan_shows_the_order_and_the_computers_and_starts_nothing(dry):
    code, lines = dry("up", "drive", "teleop", "--plan", "--computer", "laptop")
    rows = [line.split() for line in lines]
    assert code == 0 and not commands(lines)
    assert [(r[1], r[2]) for r in rows] == [
        *((name, "pi") for name in ("can", "boards", "joints", "brake", "loops", "drive")),
        ("teleop", "laptop"),
    ]
    assert all(line.endswith("would start") for line in lines)


def test_a_plan_on_a_simulator_puts_every_process_here(dry):
    code, lines = dry("up", "drive", "--plan", "--sim", "gazebo", "--computer", "laptop")
    assert code == 0 and [line.split()[1:3] for line in lines] == [
        [name, "laptop"] for name in ("brake", "sim", "loops", "drive")
    ]


def test_the_mock_starts_the_drive_stack_alone(dry):
    code, lines = dry("up", "drive", "--sim", "mock", "--computer", "laptop")
    (launch,) = commands(lines)
    assert code == 0 and launch.startswith("ros2 launch rover_fakes mock.launch.py")
    assert "hardware" not in launch


@pytest.mark.parametrize("name", ["sim", "brake"])
def test_the_mock_has_no_simulator_and_no_brake_process(dry, name):
    code, lines = dry("up", name, "--sim", "mock", "--computer", "laptop")
    assert code == 1 and f"{name} has nothing to start on mock" in "\n".join(lines)
    rows = dry("status", "--plain", "--sim", "mock", "--computer", "laptop")[1]
    assert not any(line.split()[:1] == [name] for line in rows)


def test_a_process_does_not_start_where_its_hardware_is_missing(dry):
    code, lines = dry("up", "can", "--here", "--computer", "laptop")
    assert code == 1 and not commands(lines)
    assert "can uses can, which laptop does not have (pi does)" in "\n".join(lines)
    assert dry("up", "drive", "--sim", "mock", "--here", "--computer", "laptop")[0] == 0


def test_a_system_starts_its_processes_as_if_each_was_named(dry):
    (system,) = commands(dry("up", "autonomy", "--computer", "laptop")[1])
    (named,) = commands(dry("up", "localization", "nav", "--computer", "laptop")[1])
    assert system == named
    assert system.endswith(" --needed=can,boards,joints,brake,loops,drive")


def test_an_argument_goes_to_every_process_of_the_system(dry):
    (ssh,) = commands(dry("up", "autonomy", "a=1", "--computer", "laptop")[1])
    assert "--for=localization,nav a:=1" in ssh


def test_a_system_stops_and_restarts_as_its_processes(dry):
    down = commands(dry("down", "autonomy", "--alone", "--computer", "laptop")[1])
    assert len(down) == 1 and "rover down nav localization --here" in down[0]
    again = commands(dry("restart", "mobility", "--here", "--computer", "pi")[1])
    assert again[0].startswith("stop drive") and "mobility.launch.py" in again[1]


def test_logs_of_a_system_are_those_of_its_only_process(dry):
    code, lines = dry("logs", "mobility", "--computer", "laptop")
    assert code == 0 and "rover logs drive --here" in commands(lines)[0]
    code, lines = dry("logs", "autonomy", "--computer", "laptop")
    assert code == 1 and not commands(lines)
    assert "autonomy is localization and nav" in "\n".join(lines)


def test_on_puts_the_process_named_on_that_computer(dry):
    ssh, launch = commands(dry("up", "nav", "on:Laptop", "--computer", "laptop")[1])
    assert "rover up can boards joints brake loops drive localization --here" in ssh
    assert launch.startswith("ros2 launch rover_nav2")


def test_a_plan_shows_the_computer_of_on(dry):
    code, lines = dry("up", "autonomy", "on:laptop", "--plan", "--computer", "laptop")
    places = {line.split()[1]: line.split()[2] for line in lines}
    assert code == 0 and places["nav"] == places["localization"] == "laptop"
    assert places["drive"] == "pi"


@pytest.mark.parametrize(
    ("words", "reason"),
    [
        (["up", "can", "on:laptop"], "can uses can, which laptop does not have"),
        (["up", "nav", "on:toaster"], "toaster is not a computer"),
        (["up", "nav", "on:laptop", "--sim", "mock"], "leave out on:laptop"),
        (["down", "on:laptop"], "on:laptop is not a process"),
    ],
)
def test_a_wrong_on_is_refused_and_nothing_runs(dry, words, reason):
    code, lines = dry(*words, "--computer", "laptop")
    assert code == 1 and not commands(lines) and reason in "\n".join(lines)


def test_on_goes_once_and_not_with_here(dry):
    assert dry("up", "nav", "on:pi", "on:laptop", "--computer", "laptop")[0] == 2
    assert dry("up", "nav", "on:pi", "--here", "--computer", "laptop")[0] == 2


def test_another_computer_can_ask_what_was_started_here(dry, own_home, monkeypatch):
    folder = own_home.parents[2] / ".rover" / "processes"
    folder.mkdir(parents=True)
    (folder / "nav.pid").write_text('1\nlog\n{"simulator": ""}\n')  # program 1 always runs
    (folder / "drive.pid").write_text('1\nlog\n{"simulator": "gazebo"}\n')
    code, lines = dry("status", "--started", "--here", "--plain", "--computer", "pi")
    assert code == 0 and lines == ["nav"]
