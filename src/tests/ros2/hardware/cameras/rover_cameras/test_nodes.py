"""The driver, tiler and servo nodes on real topics, with fake cameras and a fake board."""

import math
import threading
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import pytest
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from fake_servo_board import FakeServoBoard
from fake_window import FakeWindow
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rover_cameras.capture.camera_driver_node import CameraDriverNode
from rover_cameras.jpeg import JpegCodec
from rover_cameras.servo.board import ServoBoard
from rover_cameras.servo.camera_servo_node import CameraServoNode
from rover_cameras.tile.camera_tiler_node import CameraTilerNode
from rover_cameras.view.camera_viewer_node import CameraViewerNode
from rover_configs import ConfigFiles
from rover_msgs.action import JogCameraServo
from rover_msgs.srv import SelectCameraMode
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    Probe,
    contract_problems,
    file_overrides,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Int32, String

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_cameras"))
FILE = ConfigFiles().path("cameras/cameras.yaml")
CONTRACT = SHARE / "contract.yaml"
TWO = {"camera_names": ["cam1", "cam2"]}


def overrides(node, **values):
    return file_overrides(node, FILE, **values)


class Camera:
    """A capture that gives one grey frame for ever."""

    def read(self):
        return True, np.full((90, 160, 3), 128, np.uint8)

    def release(self):
        pass


def driver(open_capture=lambda pipeline: Camera(), **values):
    values = {"camera_name": "cam1", "retry_period": 0.1, **values}
    return CameraDriverNode(
        open_capture=open_capture, parameter_overrides=overrides("camera_driver", **values)
    )


def tiler(**values):
    return CameraTilerNode(parameter_overrides=overrides("camera_tiler", **{**TWO, **values}))


def servo(boards, **values):
    """boards: {camera name: FakeServoBoard}."""
    by_address = {f"192.0.2.{200 + i}": boards[name] for i, name in enumerate(boards, start=1)}

    def make_board(address, port, timeout):
        return ServoBoard("127.0.0.1", by_address[address].port, timeout)

    values = {"camera_names": list(boards), "step_delay": 0.01, **values}
    return CameraServoNode(
        make_board=make_board, parameter_overrides=overrides("camera_servo", **values)
    )


def test_the_driver_publishes_jpeg_of_its_camera_and_reports_ok(ros):
    probe = Probe("driver_probe")
    probe.listen("cameras/cam1/compressed", CompressedImage, qos_profile_sensor_data)
    probe.listen("diagnostics", DiagnosticArray)
    with ros.running(probe, driver()):
        msg = probe.wait_for_messages("cameras/cam1/compressed", 3)[-1]
        assert msg.header.frame_id == "cam1" and msg.format == "jpeg"
        assert JpegCodec.decode(msg.data).shape == (90, 160, 3)
        wait_for(
            lambda: any(
                m.status[0].level == DiagnosticStatus.OK for m in probe.messages("diagnostics")
            ),
            5,
            "an OK status",
        )


def test_the_driver_stays_up_without_its_camera_and_says_so(ros):
    def refuse(pipeline):
        raise RuntimeError("no route to camera")

    probe = Probe("driver_probe")
    probe.listen("diagnostics", DiagnosticArray)
    with ros.running(probe, driver(refuse)):
        status = probe.wait_for_messages("diagnostics", 2)[-1].status[0]
        assert status.level == DiagnosticStatus.ERROR and "no route" in status.message


def test_the_decoder_cannot_be_changed_while_the_driver_runs(ros):
    node = driver()
    with ros.running(node):
        result = node.set_parameters([Parameter("hw_decode", value=True)])[0]
        assert not result.successful and "read at start" in result.reason
        assert node.get_parameter("hw_decode").value is False


def frame(colour):
    data = JpegCodec.encode(np.full((90, 160, 3), colour, np.uint8), 90)
    return CompressedImage(format="jpeg", data=data)


def tiled_probe():
    probe = Probe("tiler_probe")
    probe.listen("cameras/tiled/compressed", CompressedImage, qos_profile_sensor_data)
    probe.listen("cameras/tiled/mode", Int32, LATCHED)
    probe.listen("cameras/tiled/names", String, LATCHED)
    return probe


def pixel(probe, x, y):
    picture = JpegCodec.decode(probe.messages("cameras/tiled/compressed")[-1].data)
    return int(picture[y, x, 0])


def test_one_camera_stopping_leaves_the_others_live(ros):
    probe = tiled_probe()
    probe.every(
        0.05,
        lambda: frame(200),
        CompressedImage,
        "cameras/cam1/compressed",
        qos_profile_sensor_data,
    )
    cam2 = probe.create_publisher(
        CompressedImage, "cameras/cam2/compressed", qos_profile_sensor_data
    )
    with ros.running(probe, tiler(stale_after=0.5, output_rate=20.0)):
        wait_for(lambda: cam2.get_subscription_count() == 1, 5, "the tiler")

        def both():
            cam2.publish(frame(100))
            if not probe.messages("cameras/tiled/compressed"):
                return False
            return pixel(probe, 320, 100) > 190 and 90 < pixel(probe, 960, 100) < 110

        wait_for(both, 8, "both cameras in the picture")
        wait_for(lambda: pixel(probe, 960, 100) < 10, 8, "NO SIGNAL where cam2 was")
        before = probe.count("cameras/tiled/compressed")
        wait_for(lambda: probe.count("cameras/tiled/compressed") > before + 5, 5, "a live feed")
        assert pixel(probe, 320, 100) > 190


def click(probe, x_norm):
    request = SelectCameraMode.Request(x_norm=x_norm, y_norm=0.5)
    return probe.call(SelectCameraMode, "cameras/select_mode", request)


def test_a_click_selects_the_camera_and_a_late_listener_is_told(ros):
    probe = tiled_probe()
    with ros.running(probe, tiler()):
        probe.wait_for_messages("cameras/tiled/names")
        assert probe.messages("cameras/tiled/names")[-1].data == "cam1,cam2"
        answer = probe.call(
            SelectCameraMode,
            "cameras/select_mode",
            SelectCameraMode.Request(x_norm=0.75, y_norm=0.5),
        )
        assert (answer.success, answer.mode, answer.camera) == (True, 2, "cam2")
        wait_for(lambda: probe.messages("cameras/tiled/mode")[-1].data == 2, 5, "the mode")
        miss = probe.call(
            SelectCameraMode,
            "cameras/select_mode",
            SelectCameraMode.Request(x_norm=5.0, y_norm=0.5),
        )
        assert (miss.success, miss.mode, miss.camera) == (False, 2, "cam2")
        late = Probe("late_listener")
        late.listen("cameras/tiled/mode", Int32, LATCHED)
        with ros.running(late):
            assert late.wait_for_messages("cameras/tiled/mode")[-1].data == 2


LEFT, UP, RIGHT, DOWN = 65361, 65362, 65363, 65364  # cv2.waitKeyEx codes of the arrows


def viewer(window, quits=None, **values):
    on_quit = None if quits is None else lambda: quits.append(True)
    return CameraViewerNode(
        make_window=lambda title: window,
        on_quit=on_quit,
        parameter_overrides=overrides("camera_viewer", **values),
    )


def live(window):
    """True once the window shows a picture that is not announced as missing."""
    return bool(window.caption) and not window.caption.startswith("NO PICTURE")


def test_the_viewer_shows_the_picture_with_what_the_tiler_says(ros):
    window = FakeWindow()
    probe = Probe("viewer_probe")
    names = probe.create_publisher(String, "cameras/tiled/names", LATCHED)
    mode = probe.create_publisher(Int32, "cameras/tiled/mode", LATCHED)
    names.publish(String(data="cam1,cam2"))
    mode.publish(Int32(data=2))
    probe.every(0.05, lambda: frame(120), CompressedImage, "cameras/tiled/compressed",
                qos_profile_sensor_data)  # fmt: skip
    with ros.running(probe, viewer(window)):
        wait_for(lambda: window.caption and "cam2 large" in window.caption, 5, "the caption")
        wait_for(lambda: live(window), 5, "a live picture")
        image = window.shown[-1][0]
        assert image.shape == (90, 160, 3) and abs(int(image[50, 80, 0]) - 120) < 8


def test_the_viewer_says_so_when_no_picture_comes(ros):
    window = FakeWindow()
    with ros.running(viewer(window, stale_after=0.2)):
        wait_for(lambda: window.caption, 5, "a first drawing")
        assert window.caption.startswith("NO PICTURE")
        assert window.shown[0][0].shape == (540, 960, 3)  # the empty one


def test_a_click_on_the_viewer_selects_the_camera_at_the_tiler(ros):
    window = FakeWindow()
    probe = tiled_probe()
    with ros.running(probe, tiler(), viewer(window)):
        wait_for(lambda: live(window), 8, "a picture in the window")
        wait_for(lambda: "grid" in window.caption, 5, "the mode")
        window.click(0.75, 0.5)
        wait_for(lambda: probe.messages("cameras/tiled/mode")[-1].data == 2, 5, "mode 2")
        wait_for(lambda: "cam2 large" in window.caption, 5, "the caption of mode 2")
        window.click(5.0, 0.5)  # a miss only reaches the log
        window.click(0.25, 0.5)  # the large view goes back to the grid
        wait_for(lambda: probe.messages("cameras/tiled/mode")[-1].data == 0, 5, "the grid")


def test_the_arrows_turn_the_target_camera_and_the_digits_pick_it(ros):
    cam1, cam2 = FakeServoBoard(angle=100), FakeServoBoard(angle=100)
    window = FakeWindow()
    node = servo({"cam1": cam1, "cam2": cam2})
    try:
        with ros.running(tiler(), viewer(window), node):
            node.first_read.join(timeout=5)  # a jog is refused while the angles are first read
            wait_for(lambda: live(window) and "arrows turn cam1" in window.caption, 8, "names")
            window.press(RIGHT)  # pan, 2 degrees
            wait_for(lambda: cam1.angles[1] == 102, 8, "cam1 panned")
            window.press(ord("2"))
            wait_for(lambda: "arrows turn cam2" in window.caption, 5, "cam2 as target")
            window.press(UP)  # tilt
            wait_for(lambda: cam2.angles[2] == 102, 8, "cam2 tilted")
            window.press(ord("9"))  # there is no ninth camera: the target stays
            wait_for(lambda: not window._keys, 5, "the key read")
            assert "arrows turn cam2" in window.caption
        assert cam1.angles == {1: 102, 2: 100} and cam2.angles == {1: 100, 2: 102}
    finally:
        cam1.close()
        cam2.close()


def test_a_key_with_no_server_listening_is_dropped_not_queued(ros):
    window = FakeWindow()
    probe = Probe("names_probe")
    probe.create_publisher(String, "cameras/tiled/names", LATCHED).publish(String(data="cam1"))
    with ros.running(probe, viewer(window)):
        wait_for(lambda: "arrows turn cam1" in (window.caption or ""), 5, "names")
        window.press(LEFT)
        wait_for(lambda: not window._keys, 5, "the key read")
        window.click(0.5, 0.5)  # no picture yet, nobody to answer: nothing happens
        wait_for(lambda: not window._clicks, 5, "the click read")


def test_q_or_closing_the_window_quits_once(ros):
    window, quits = FakeWindow(), []
    with ros.running(viewer(window, quits)):
        wait_for(lambda: window.caption, 5, "a first drawing")
        assert quits == []
        window.press(ord("q"))
        window.open = False
        wait_for(lambda: quits, 5, "the quit")
        wait_for(lambda: not window._keys, 5, "the key read")
    assert quits == [True] and window.closed


@contextmanager
def on_threads(node):
    """Spin as camera_servo runs: on several threads, so a cancel arrives while a jog executes."""
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown()
        thread.join(timeout=5)
        node.destroy_node()


@pytest.fixture
def board():
    fake = FakeServoBoard(angle=100)
    yield fake
    fake.close()


def jog(probe, client, camera="cam1", which=JogCameraServo.Goal.PAN, degrees=12.0):
    wait_for(client.server_is_ready, 5, "the action server")
    goal = JogCameraServo.Goal(camera=camera, servo=which, delta=math.radians(degrees))
    sent = client.send_goal_async(goal)
    wait_for(sent.done, 5, "the goal answer")
    result = sent.result().get_result_async()
    wait_for(result.done, 10, "the result")
    return result.result().result


def test_a_jog_moves_in_small_steps_and_reports_radians(ros, board):
    probe = Probe("jog_probe")
    probe.listen("cameras/joint_states", JointState)
    client = ActionClient(probe, JogCameraServo, "cameras/jog_servo")
    with ros.running(probe, servo({"cam1": board})):
        result = jog(probe, client)
        assert result.success, result.message
        assert result.angle == pytest.approx(math.radians(112))
        assert [to for _, _, to in board.moves] == [105, 110, 112]

        def pan():
            msgs = probe.messages("cameras/joint_states")
            if not msgs:
                return None
            return dict(zip(msgs[-1].name, msgs[-1].position, strict=True)).get("cam1_pan")

        wait_for(lambda: pan() == pytest.approx(math.radians(112)), 5, "the joint state")
        unknown = jog(probe, client, camera="cam7")
        assert not unknown.success and math.isnan(unknown.angle)


def test_a_cancelled_jog_stops_where_it_is(ros, board):
    probe = Probe("cancel_probe")
    client = ActionClient(probe, JogCameraServo, "cameras/jog_servo")
    steps = []
    node = servo({"cam1": board}, step_delay=0.3)
    with ros.running(probe), on_threads(node):
        node.first_read.join(timeout=5)  # a jog is refused while the angles are first read
        wait_for(client.server_is_ready, 5, "the action server")
        goal = JogCameraServo.Goal(camera="cam1", servo=1, delta=math.radians(60.0))
        sent = client.send_goal_async(goal, feedback_callback=steps.append)
        wait_for(sent.done, 5, "the goal answer")
        result = sent.result().get_result_async()
        wait_for(lambda: steps, 5, "the first step")
        cancel = sent.result().cancel_goal_async()
        wait_for(cancel.done, 5, "the cancel answer")
        assert cancel.result().goals_canceling
        wait_for(result.done, 10, "the result")
    answer = result.result()
    assert answer.status == GoalStatus.STATUS_CANCELED and not answer.result.success
    assert board.angles[1] < 160  # it never reached the target
    assert answer.result.angle == pytest.approx(math.radians(board.angles[1]))


@pytest.mark.parametrize("group", ["driver", "tiler", "servo", "viewer"])
def test_each_node_matches_the_contract(ros, board, group):
    make = {
        "driver": driver,
        "tiler": lambda: tiler(camera_names=["cam1"]),
        "servo": lambda: servo({"cam1": board}),
        "viewer": lambda: viewer(FakeWindow()),
    }[group]
    watcher = Probe("contract_watcher")
    with ros.running(watcher, make()):
        contract = load_contract(CONTRACT, by=group)
        assert contract_problems(watcher, contract, [f"camera_{group}"]) == []


def test_the_parameter_file_has_no_misspelt_names(ros, board):
    nodes = {
        "camera_driver": driver(),
        "camera_tiler": tiler(),
        "camera_servo": servo({"cam1": board}),
        "camera_viewer": viewer(FakeWindow()),
    }
    shared = yaml.safe_load(FILE.read_text())["/**"]["ros__parameters"]
    try:
        for name, node in nodes.items():
            own = yaml_parameters(FILE, name)
            own = {k: v for k, v in own.items() if k.split(".")[0] not in shared}
            assert unknown_parameters(node, own) == []
        everyone = set().union(*(n.get_parameters_by_prefix("") for n in nodes.values()))
        unread = {k for k in shared if k != "cameras"} - everyone
        assert unread == set()
    finally:
        for node in nodes.values():
            node.destroy_node()


@pytest.mark.parametrize(
    "make,bad",
    [
        (tiler, {"output_rate": 0.0}),
        (tiler, {"tile_width": -1}),
        (driver, {"read_timeout": 0.0}),
        (driver, {"camera_name": "cam99"}),
        (lambda **bad: viewer(FakeWindow(), **bad), {"display_rate": 0.0}),
        (lambda **bad: viewer(FakeWindow(), **bad), {"jog_step_deg": -2.0}),
    ],
)
def test_a_wrong_setting_stops_the_node_at_start(ros, make, bad):
    with pytest.raises((ValueError, RuntimeError)):
        make(**bad)
