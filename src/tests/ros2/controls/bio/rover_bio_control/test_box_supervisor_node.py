"""box_supervisor against a fake biobox_driver: box switch, LED and Peltier, refusals."""

import pytest
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rover_bio_control.box_supervisor.box_supervisor_node import BoxSupervisorNode
from rover_bio_control.settings import PackageFiles
from rover_msgs.action import SelectBox
from rover_msgs.msg import BioboxOutputs
from rover_msgs.srv import ConnectBox
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from rover_test_utils.waiting import settle
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, UInt8

pytestmark = pytest.mark.ros

SHORT = {
    "connect_timeout": 1.0,
    "first_frame_timeout": 1.0,
    "confirm_timeout": 0.5,
    "max_on_time": 30.0,
    "tick_rate": 20.0,
}


def build(**params):
    """box_supervisor with its files and names, and short timeouts."""
    overrides = [Parameter(k, value=v) for k, v in {**SHORT, **params}.items()]
    return BoxSupervisorNode(
        cli_args=PackageFiles().cli_args("box_supervisor"), parameter_overrides=overrides
    )


class FakeBioboxDriver(Probe):
    """Stands in for biobox_driver and its boards, as the real board and driver behave: one
    board_state on each connect, and one after each relay_commands message (the driver asks for
    it), with the board's actual outputs. answer=False: the board never answers."""

    def __init__(self, serve=True, frames=True, answer=True):
        super().__init__("fake_biobox_driver")
        self.connects = []
        self.box = 0
        self.outputs = {}  # box -> (led, peltier) of that board
        self.answer = answer
        if serve:
            self.create_service(ConnectBox, "biobox/connect_box", self._on_connect)
        feed = self.create_publisher(CompressedImage, "feed", 5)
        if frames:
            self.create_timer(0.1, lambda: self.box and feed.publish(CompressedImage()))
        self.state = self.create_publisher(BioboxOutputs, "biobox/board_state", 10)
        self.listen("relay_commands", BioboxOutputs)
        self.create_subscription(BioboxOutputs, "relay_commands", self._on_command, 10)

    def _on_connect(self, request, response):
        self.connects.append((request.box, request.address))
        self.box = request.box
        self._send_state()
        response.success, response.message = True, "connected"
        return response

    def _on_command(self, command):
        if command.box == self.box:
            self.outputs[self.box] = (command.led, command.peltier)
        self._send_state()

    def _send_state(self):
        if self.answer and self.box:
            led, peltier = self.outputs.get(self.box, (False, False))
            self.state.publish(BioboxOutputs(box=self.box, led=led, peltier=peltier))


class Operator(Probe):
    """The dashboard: sends SelectBox goals, output requests and listens to the results."""

    def __init__(self):
        super().__init__("operator")
        self.select = ActionClient(self, SelectBox, "biobox/select_box")
        self.request = self.create_publisher(BioboxOutputs, "biobox/output_request", 10)
        self._assay = None  # made on first use: a publisher of its own counts as an assay
        self.listen("biobox/active_box", UInt8, LATCHED)
        self.listen("biobox/output_state", BioboxOutputs, LATCHED)
        self.feedback = []

    def destroy_node(self):
        """Destroy the action client too: Node.destroy_node leaves it alive."""
        self.select.destroy()
        super().destroy_node()

    def assay_running(self, running):
        """Publish assay_running, latched, as assay_supervisor does."""
        if self._assay is None:
            self._assay = self.create_publisher(Bool, "biobox/assay_running", LATCHED)
        self._assay.publish(Bool(data=running))

    def send(self, box):
        """The goal handle of a SelectBox goal for box."""
        wait_for(lambda: self.select.server_is_ready(), 10, "select_box")
        goal = SelectBox.Goal(box=box)
        future = self.select.send_goal_async(goal, lambda f: self.feedback.append(f.feedback.stage))
        return wait_for(lambda: future.done() and future.result(), 10, "the goal answer")

    def result(self, handle, timeout=10):
        future = handle.get_result_async()
        return wait_for(lambda: future.done() and future.result(), timeout, "the result").result

    def active_boxes(self):
        return [m.data for m in self.messages("biobox/active_box")]


def select(operator, box):
    handle = operator.send(box)
    assert handle.accepted
    return operator.result(handle)


def test_a_goal_connects_the_box_and_announces_it_after_the_first_frame(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        result = select(operator, 2)
        assert (result.success, result.active_box, result.address) == (True, 2, "192.168.0.70")
        assert driver.connects == [(2, "192.168.0.70")]
        wait_for(lambda: operator.active_boxes()[-1:] == [2], 5, "active_box 2")
        assert operator.active_boxes()[0] == 0
        assert operator.feedback[0] == "connecting"


def test_a_second_box_switches_the_old_box_off_first(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 1)
        operator.request.publish(BioboxOutputs(box=1, led=True, peltier=True))
        wait_for(
            lambda: driver.count("relay_commands")
            and driver.messages("relay_commands")[-1].peltier,
            5,
            "peltier on",
        )
        before = driver.count("relay_commands")
        result = select(operator, 3)
        assert result.success and "not confirmed" not in result.message
        commands = [(m.box, m.led, m.peltier) for m in driver.messages("relay_commands")[before:]]
        assert commands[0] == (1, False, False)
        assert driver.connects[-1] == (3, "192.168.0.71")
        assert operator.active_boxes()[-2:] == [0, 3]


def test_an_old_box_that_does_not_confirm_off_is_switched_and_reported(ros):
    driver, operator = FakeBioboxDriver(answer=False), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 1)
        result = select(operator, 2)
        assert result.success and "old box off not confirmed" in result.message


def test_a_request_is_sent_to_the_driver_and_confirmed_by_the_board(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 4)
        operator.request.publish(BioboxOutputs(box=4, led=True, peltier=False))
        wait_for(lambda: any(m.led for m in driver.messages("relay_commands")), 5, "led on command")

        def confirmed():
            last = operator.messages("biobox/output_state")[-1:]
            return last and last[0].led and last[0].confirmed and last[0].box == 4

        wait_for(confirmed, 5, "a confirmed led on")


def test_a_driver_that_is_down_fails_the_goal(ros):
    driver, operator = FakeBioboxDriver(serve=False), Operator()
    with ros.running(driver, operator, build()):
        result = select(operator, 2)
        assert not result.success and result.active_box == 0
        assert "biobox_driver" in result.message


def test_no_frame_after_the_connect_fails_the_goal(ros):
    driver, operator = FakeBioboxDriver(frames=False), Operator()
    with ros.running(driver, operator, build()):
        result = select(operator, 2)
        assert not result.success and "no frame" in result.message


def test_a_goal_during_an_assay_run_is_aborted_with_the_reason(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        operator.assay_running(True)
        settle(1.0)  # the latched flag reaches box_supervisor
        result = select(operator, 1)
        assert (result.success, result.message) == (False, "assay run in progress")
        assert driver.connects == []


def test_a_second_goal_while_switching_is_aborted_and_leaves_the_switch_alone(ros):
    driver, operator = FakeBioboxDriver(frames=False), Operator()
    with ros.running(driver, operator, build(first_frame_timeout=3.0)):
        first = operator.send(1)
        assert first.accepted
        wait_for(lambda: driver.connects, 5, "the first connect")
        second = select(operator, 2)
        assert (second.success, second.message) == (False, "a box switch is running")
        assert driver.connects == [(1, "192.168.0.69")]
        assert "no frame from box 1" in operator.result(first).message


def test_a_box_outside_1_to_4_fails_with_its_number(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        result = select(operator, 5)
        assert not result.success and "box 5" in result.message


def test_destroying_the_node_removes_select_box_from_the_graph(ros):
    watcher = Probe("select_box_watcher")
    client = ActionClient(watcher, SelectBox, "biobox/select_box")
    with ros.running(watcher):
        with ros.running(build()):
            wait_for(client.server_is_ready, 10, "select_box served")
        wait_for(lambda: not client.server_is_ready(), 5, "select_box gone")
        client.destroy()


def last_output_state(operator):
    last = operator.messages("biobox/output_state")[-1:]
    return last[0] if last else None


def test_switching_away_from_a_box_with_its_outputs_off_confirms_the_off(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 1)
        result = select(operator, 2)
        assert result.success and "not confirmed" not in result.message


def test_after_a_switch_the_new_box_outputs_are_confirmed(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 1)
        select(operator, 3)

        def confirmed_off():
            state = last_output_state(operator)
            return state and state.box == 3 and state.confirmed and not state.led

        wait_for(confirmed_off, 5, "box 3 confirmed off")


def test_the_active_box_again_reconnects_and_keeps_its_outputs(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 2)
        operator.request.publish(BioboxOutputs(box=2, led=True, peltier=True))
        wait_for(lambda: driver.outputs.get(2) == (True, True), 5, "led and peltier on")
        sent = driver.count("relay_commands")
        result = select(operator, 2)
        assert (result.success, result.message) == (True, "box 2 reconnected")
        assert driver.connects == [(2, "192.168.0.70")] * 2
        wait_for(lambda: driver.count("relay_commands") > sent, 5, "a peltier repeat")
        after = [(m.box, m.led, m.peltier) for m in driver.messages("relay_commands")[sent:]]
        assert after and all(command == (2, True, True) for command in after)
        operator.request.publish(BioboxOutputs(box=2, led=False, peltier=False))
        wait_for(lambda: driver.outputs.get(2) == (False, False), 5, "the later request")


def test_a_request_during_a_switch_is_ignored(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build(confirm_timeout=2.0)):
        select(operator, 1)
        driver.answer = False
        handle = operator.send(3)
        wait_for(lambda: "switching_off" in operator.feedback, 5, "switching_off")
        operator.request.publish(BioboxOutputs(box=1, led=False, peltier=True))
        operator.result(handle)
        assert not [m for m in driver.messages("relay_commands") if m.box == 1 and m.peltier]


def test_output_state_unconfirms_when_the_board_goes_silent(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 2)
        operator.request.publish(BioboxOutputs(box=2, led=False, peltier=True))

        def state(confirmed):
            last = last_output_state(operator)
            return last and last.peltier and last.confirmed == confirmed

        wait_for(lambda: state(True), 5, "peltier on confirmed")
        driver.answer = False
        sent = driver.count("relay_commands")
        wait_for(lambda: driver.count("relay_commands") > sent, 5, "the next repeat")
        wait_for(lambda: state(False), SHORT["confirm_timeout"] + 0.3, "confirmed false")


def test_a_stale_assay_running_from_a_stopped_publisher_does_not_block_a_switch(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    assay = Probe("stopped_assay_supervisor")
    flag = assay.create_publisher(Bool, "biobox/assay_running", LATCHED)
    with ros.running(driver, operator, build()):
        with ros.running(assay):
            flag.publish(Bool(data=True))
            settle(1.0)  # the latched True reaches box_supervisor
        result = select(operator, 2)
        assert (result.success, result.active_box) == (True, 2)


def test_a_refused_goal_reports_the_active_box_and_its_address(ros):
    driver, operator = FakeBioboxDriver(), Operator()
    with ros.running(driver, operator, build()):
        select(operator, 1)
        operator.assay_running(True)
        settle(1.0)
        result = select(operator, 3)
        assert (result.success, result.active_box, result.address) == (False, 1, "192.168.0.69")


def test_a_qos_depth_below_one_stops_the_node():
    with pytest.raises(ValueError, match="qos.feed_depth"):
        build(**{"qos.feed_depth": 0})
