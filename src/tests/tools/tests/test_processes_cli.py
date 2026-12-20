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
    assert code == 0 and len(ssh) == 2
    assert ssh[0].endswith("cd ~/rover_2027 && tools/rover up --here --plain can boards joints")
    assert "<pi-address>" in ssh[0] and "<nuc-address>" in ssh[1]
    assert ssh[1].endswith("tools/rover up --here --plain brake loops drive localization nav")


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
    assert ssh[0].endswith("tools/rover down --here --plain drive")
    assert ssh[1].endswith("tools/rover down --here --plain boards")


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
    assert "jetson" in text and "wheel_controller" not in text


def test_status_verbose_lists_the_nodes(dry):
    assert "wheel_controller" in "\n".join(dry("status", "-v", "--plain")[1])


def test_logs_of_a_remote_process_are_read_there(dry):
    code, lines = dry("logs", "nav", "-f", "--computer", "laptop")
    assert code == 0 and commands(lines)[0].endswith("tools/rover logs --here --plain -f nav")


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
