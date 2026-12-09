"""The call-and-report helper of the e-stop client and the steer mode channel, with fake nodes."""

import sys

import pytest
from rover_node_kit.node.service_call import ServiceCall

pytestmark = pytest.mark.unit


class FakeFuture:
    def __init__(self):
        self.callbacks = []
        self.result_value, self.error = None, None

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        if self.error:
            raise self.error
        return self.result_value

    def finish(self, value=None, error=None):
        self.result_value, self.error = value, error
        for callback in self.callbacks:
            callback(self)


class FakeClient:
    def __init__(self):
        self.ready = True
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.futures.append(FakeFuture())
        return self.futures[-1]


class FakeLog:
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(("info", text))

    def warn(self, text):
        self.lines.append(("warn", text))


class SiteLog(FakeLog):
    """Like the logger of rclpy: a line of code that logs keeps the severity of its first call,
    and a call with another severity from the same line raises ValueError."""

    def __init__(self):
        super().__init__()
        self.sites = {}

    def _say(self, level, text):
        caller = sys._getframe(2)  # the line that called info or warn
        site = (caller.f_code.co_filename, caller.f_lineno)
        if self.sites.setdefault(site, level) != level:
            raise ValueError("Logger severity cannot be changed between calls.")
        self.lines.append((level, text))

    def info(self, text):
        self._say("info", text)

    def warn(self, text):
        self._say("warn", text)


class FakeNode:
    def __init__(self):
        self.client, self.log = FakeClient(), FakeLog()

    def create_client(self, kind, name):
        return self.client

    def get_logger(self):
        return self.log


class Answer:
    def __init__(self, success, message):
        self.success, self.message = success, message


def make(on_answer=None):
    node = FakeNode()
    return node, ServiceCall(node, object, "safety/estop_request", "e-stop", on_answer)


def test_a_service_that_is_not_up_is_reported_at_once_and_nothing_is_sent():
    node, call = make()
    node.client.ready = False
    assert call.send("req", "stop") is False
    assert node.client.futures == []
    assert node.log.lines == [
        ("warn", "e-stop stop: no answer: safety/estop_request is not available")
    ]


def test_a_quiet_send_to_a_service_that_is_not_up_says_nothing():
    node, call = make()
    node.client.ready = False
    assert call.send("req", "stop", quiet=True) is False
    assert node.log.lines == []


def test_an_answer_goes_to_the_log_and_to_the_callback_with_its_wording():
    answers = []
    node, call = make(lambda ok, text: answers.append((ok, text)))
    done = []
    assert call.send("req", "release", done.append) is True
    node.client.futures[0].finish(Answer(False, "refused: too soon"))
    assert node.log.lines == [("warn", "e-stop release: refused: too soon")]
    assert answers == [(False, "refused: too soon")] and done == [True]


def test_a_service_that_dies_mid_call_is_reported_as_no_answer():
    answers = []
    node, call = make(lambda ok, text: answers.append((ok, text)))
    done = []
    call.send("req", "stop", done.append)
    node.client.futures[0].finish(error=RuntimeError("gone"))
    assert answers == [(False, "no answer: gone")] and done == [False]


def test_a_success_is_logged_as_info():
    node, call = make()
    call.send("req", "stop")
    node.client.futures[0].finish(Answer(True, "stopped"))
    assert node.log.lines == [("info", "e-stop stop: stopped")]


def test_answers_of_both_severities_are_logged_by_lines_of_their_own():
    node, call = make()
    node.log = SiteLog()
    node.client.ready = False
    call.send("req", "stop")  # warn: the service is down
    node.client.ready = True
    call.send("req", "stop")
    node.client.futures[0].finish(Answer(True, "stopped"))  # info
    call.send("req", "release")
    node.client.futures[1].finish(Answer(False, "refused"))  # warn again
    assert [level for level, _ in node.log.lines] == ["warn", "info", "warn"]
