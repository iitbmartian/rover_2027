"""The runner: no node starts twice, down stops the process named only, one `rover up` at a time."""

import fcntl

import pytest
from processes_fakes import Rig

from app.output import DONE, FAILED, SKIPPED
from stack.state import RunLock

pytestmark = pytest.mark.unit


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def test_a_process_starts_with_its_launch_file_and_waits_for_its_nodes(rig):
    assert rig.runner.up(["can"]) == 0
    assert rig.world.started == [["ros2", "launch", "rover_can_bus", "can.launch.py"]]
    assert rig.states() == {"can": DONE}
    assert rig.runner.pids.alive("can")
    assert rig.state.log_file("can").exists()


def test_the_loops_start_only_the_wheel_nodes_of_the_drive_stack(rig):
    rig.runner.up(["can", "boards", "loops"])
    words = rig.world.started[-1]
    assert words[2:4] == ["rover_bringup", "mobility.launch.py"]
    assert not any(w.startswith(("domain:=", "parameters:=")) for w in words)  # the default
    assert "drive_nodes:=wheel_controller" in words


def test_the_brake_starts_before_the_controls_and_the_joystick_brings_no_second_one(rig):
    rig.runner.up(["brake", "loops", "drive", "teleop"])
    brake, controls, joystick = rig.world.started
    assert brake[2:5] == ["rover_teleop", "teleop.launch.py", "input:=none"]
    assert controls[3] == "mobility.launch.py"
    assert "input:=joy" in joystick and "brake:=false" in joystick


def test_a_process_that_runs_is_skipped_and_nothing_starts(rig):
    rig.runner.up(["can"])
    rig.world.started.clear()
    assert rig.runner.up(["can"]) == 0
    assert rig.world.started == []
    assert rig.out.steps[-1][1] == SKIPPED and "no copy" in rig.out.steps[-1][2]
    assert rig.world.nodes.count("can_supervisor") == 1


def test_nodes_started_by_hand_count_as_running(rig):
    rig.world.nodes += rig.processes.get("can").nodes
    rig.runner.up(["can", "boards"])
    assert [w[2] for w in rig.world.started] == ["rover_can_boards"]


def test_only_the_missing_boards_start_when_some_run(rig):
    rig.world.nodes += ["fr_board", "fl_board"]
    assert rig.runner.up(["boards"]) == 0
    words = rig.world.started[-1]
    assert "boards:=br,bl,wrist,shoulder,elbow,base,gripper" in words
    assert sorted(set(rig.world.nodes)) == sorted(rig.processes.get("boards").nodes)
    assert len(rig.world.nodes) == 9


def test_a_process_partly_up_without_a_way_to_start_the_rest_is_refused(rig):
    rig.world.nodes += ["can_supervisor", "can_bus_can0"]
    assert rig.runner.up(["can"]) == 1
    assert rig.world.started == []
    title, lines, fix, _ = rig.out.errors[0]
    assert "partly up" in title and "can_manager_can0" in title
    assert "cannot start only the missing nodes" in lines[0] and fix == "rover restart can"


def test_a_launch_that_would_start_a_running_node_again_is_refused(rig):
    rig.world.nodes += ["wheel_controller", "twist_mux"]
    assert rig.runner.up(["drive"]) == 1
    assert rig.world.started == []
    assert "also starts" in rig.out.errors[0][0]


def test_loops_and_drive_in_one_command_share_one_launch(rig):
    assert rig.runner.up(["loops", "drive"]) == 0
    assert len(rig.world.started) == 1
    assert (
        "drive_nodes:=wheel_controller,swerve_kinematics,wheel_odometry" in (rig.world.started[0])
    )
    assert rig.states() == {"loops": DONE, "drive": DONE}
    assert len(rig.world.nodes) == len(set(rig.world.nodes))


def test_a_process_that_was_started_and_is_still_coming_up_is_not_started_again(rig):
    rig.world.dead_on_start = False
    rig.runner.up(["can"])
    for node in list(rig.world.nodes):
        rig.world.nodes.remove(node)  # the launch is alive but its nodes are gone
    rig.world.started.clear()
    assert rig.runner.up(["can"]) == 1
    assert rig.world.started == []
    assert "was started" in rig.out.errors[0][0]


def test_a_launch_that_dies_is_reported_with_the_log_and_the_fix(rig):
    rig.world.dead_on_start = True
    assert rig.runner.up(["can"]) == 1
    title, lines, fix, log = rig.out.errors[0]
    assert title == "can did not start" and "launch ended" in lines[0]
    assert "rover logs can" in fix and log.endswith("can.log")
    assert rig.states() == {"can": FAILED}


def test_the_camera_is_refused_when_its_driver_is_not_installed(rig):
    rig.ros.missing_packages.add("zed_wrapper")
    assert rig.runner.up(["camera"]) == 1
    assert "zed_wrapper is not installed" in rig.out.errors[0][0]
    assert rig.world.started == []


def test_a_running_rover_up_holds_the_lock(rig, tmp_path):
    rig.state.prepare()
    with RunLock(rig.state.lock_file):
        assert rig.runner.up(["can"]) == 1
    assert "another `rover up`" in rig.out.errors[0][0]
    assert rig.world.started == []
    assert rig.runner.up(["can"]) == 0  # free again


def test_the_lock_is_an_flock_of_the_state_folder(rig):
    rig.state.prepare()
    with RunLock(rig.state.lock_file):
        other = open(rig.state.lock_file, "w")
        with pytest.raises(OSError):
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
        other.close()


def test_down_stops_the_named_process_and_leaves_the_others(rig):
    rig.runner.up(["can", "boards"])
    rig.out.steps.clear()
    assert rig.runner.down(["boards"]) == 0
    assert rig.world.signals == [(rig.world.next_pid, 2)]
    assert "can_supervisor" in rig.world.nodes and "fr_board" not in rig.world.nodes
    assert rig.states() == {"boards": DONE}
    assert not rig.runner.pids.alive("boards") and rig.runner.pids.alive("can")


def test_down_goes_on_to_sigterm_when_sigint_is_not_enough(rig):
    rig.runner.up(["can"])
    rig.world.ignore_interrupt = True
    pid = rig.world.next_pid
    assert rig.runner.down(["can"]) == 0
    assert rig.world.signals == [(pid, 2), (pid, 15)]


def test_a_process_that_is_down_is_skipped(rig):
    assert rig.runner.down(["arm"]) == 0
    assert rig.states() == {"arm": SKIPPED}


def test_a_process_started_by_hand_is_reported_not_killed(rig):
    rig.world.nodes += rig.processes.get("can").nodes
    assert rig.runner.down(["can"]) == 1
    assert "not started by rover" in rig.out.errors[0][0]
    assert rig.world.signals == []


def test_processes_that_share_a_launch_do_not_stop_alone(rig):
    rig.runner.up(["can", "boards", "loops", "drive"])
    assert rig.runner.down(["drive"]) == 1
    assert "cannot stop alone" in rig.out.errors[0][0] and "loops" in rig.out.errors[0][0]
    assert rig.world.signals == []
    assert rig.runner.down(["drive", "loops"]) == 0
    assert "wheel_controller" not in rig.world.nodes and "fr_board" in rig.world.nodes


def test_a_process_above_waits_when_the_one_below_goes_down(rig):
    from stack.graph import Classifier

    rig.runner.up(["can", "boards", "arm_joints", "arm"])
    rig.runner.down(["arm_joints"])
    rig.world.nodes += ["arm_mode", "arm_joint_control", "arm_ik", "arm_boards"]
    states = Classifier(rig.processes).all(rig.world.snapshot())
    assert states["arm"].state == "waiting" and states["arm"].waits_for == ("arm_joints",)
    assert states["arm_joints"].state == "down"


def test_a_partly_up_process_shows_its_missing_node(rig):
    from stack.graph import Classifier

    rig.world.nodes += ["swerve_kinematics"]
    state = Classifier(rig.processes).all(rig.world.snapshot())["drive"]
    assert (state.state, state.missing, state.detail) == (
        "partly", ("wheel_odometry",), "wheel_odometry missing"
    )  # fmt: skip


def test_a_dry_run_prints_the_launch_and_starts_nothing(tmp_path):
    rig = Rig(tmp_path, dry_run=True)
    assert rig.runner.up(["can", "boards"]) == 0
    assert rig.shell.shown[0] == "ros2 launch rover_can_bus can.launch.py"
    assert rig.shell.shown[1].startswith("ros2 launch rover_can_boards boards.launch.py boards:=fr")
    assert rig.world.started == [] and not rig.state.root.exists()
    assert rig.runner.down(["boards"]) == 0
    assert "stop boards" in rig.shell.shown[-1] and rig.world.signals == []


def up_for_drive(rig):
    below = ["can", "boards", "loops"]
    assert rig.runner.up([*below, "drive"], needed=below) == 0


def test_what_only_ran_for_a_process_stops_after_it(rig):
    up_for_drive(rig)
    assert rig.runner.down(["drive"]) == 0  # loops shares its launch and nobody asked for it
    assert rig.runner.down_unneeded(["can", "boards", "loops"], ["drive"]) == 0
    assert rig.world.nodes == []


def test_a_process_asked_for_later_stays(rig):
    up_for_drive(rig)
    rig.runner.up(["boards"])  # already up: from now on a person wants it
    rig.runner.down(["drive"])
    rig.runner.down_unneeded(["can", "boards", "loops"], ["drive"])
    assert "fr_board" in rig.world.nodes and "can_supervisor" in rig.world.nodes
    assert "wheel_controller" not in rig.world.nodes


def test_what_another_running_process_needs_stays(rig):
    up_for_drive(rig)
    rig.runner.up(["bench"])
    rig.runner.down(["drive"])
    rig.runner.down_unneeded(["can", "boards", "loops"], ["drive"])
    assert "fr_board" in rig.world.nodes and "can_supervisor" in rig.world.nodes


def test_other_arguments_for_a_running_process_are_refused_with_the_reason(rig):
    rig.runner.up(["can"], {"can": ("rate:=5",)})
    assert rig.runner.up(["can"], {"can": ("rate:=5",)}) == 0
    assert rig.runner.up(["can"], {"can": ("rate:=9",)}) == 1
    title, lines, fix, _ = rig.out.errors[0]
    assert "already runs without rate:=9" in title and "rate:=5" in lines[0]
    assert "rover down can" in fix and len(rig.world.started) == 1


def test_a_pid_of_before_a_reboot_is_not_believed(rig):
    from stack.state import Pids

    rig.runner.up(["can"])
    assert Pids(rig.state, rig.world).alive("can")
    assert not Pids(rig.state, rig.world, boot=lambda: "another").alive("can")


def test_clear_forgets_programs_that_ended(rig):
    class Nothing:
        def end(self, wait):
            return []

    rig.runner.up(["can"])
    rig.parts.leftovers = Nothing()
    rig.world.pids.clear()
    rig.runner.clear()
    assert not rig.state.pid_file("can").exists()
