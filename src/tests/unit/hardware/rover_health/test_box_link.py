"""BoxLink connects to a WebSocket, queues what arrives, and connects again after a drop."""

import asyncio
import threading
import time

import pytest
import websockets
from rover_health.power_box.box_link import Backoff, BoxLink, BoxLinkSettings

pytestmark = pytest.mark.unit


def settings(**changes):
    values = {
        "url": "ws://box/power_box", "reconnect_first": 0.05, "reconnect_max": 0.2,
        "reconnect_factor": 2.0, "ping_interval": 5.0, "ping_timeout": 10.0,
    }  # fmt: skip
    return BoxLinkSettings(**{**values, **changes})


class OneBox:
    """A WebSocket server in a thread that sends what it is given to every client."""

    def __init__(self, port=0):
        self.port = port
        self.clients = set()
        self._ready = threading.Event()
        self._thread = None

    def start(self):
        self._ready.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        assert self._ready.wait(5)

    def stop(self):
        self.loop.call_soon_threadsafe(self.done.set)
        self._thread.join(5)

    def send(self, text):
        for client in list(self.clients):
            asyncio.run_coroutine_threadsafe(client.send(text), self.loop)

    def _run(self):
        self.loop = asyncio.new_event_loop()
        self.loop.run_until_complete(self._serve())
        self.loop.close()

    async def _serve(self):
        self.done = asyncio.Event()

        async def handle(client, path=None):
            self.clients.add(client)
            try:
                await client.wait_closed()
            finally:
                self.clients.discard(client)

        async with websockets.serve(handle, "127.0.0.1", self.port) as server:
            self.port = server.sockets[0].getsockname()[1]
            self._ready.set()
            await self.done.wait()
            # websockets 10 on Python 3.12 waits for the clients before it disconnects them
            server.close()
            await asyncio.sleep(0)
            await asyncio.gather(*(c.close(code=1001) for c in list(self.clients)))


def until(condition, what, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return
        time.sleep(0.02)
    raise AssertionError(f"timed out waiting for {what}")


@pytest.fixture
def box():
    server = OneBox()
    server.start()
    yield server
    server.stop()


def test_the_wait_grows_by_the_factor_up_to_the_maximum_and_starts_again_after_reset():
    wait = Backoff(1.0, 5.0, 2.0)
    assert [wait.next() for _ in range(5)] == [1.0, 2.0, 4.0, 5.0, 5.0]
    wait.reset()
    assert wait.next() == 1.0


@pytest.mark.parametrize(
    "changes",
    [
        {"url": "http://box/power_box"},
        {"reconnect_first": 0.0},
        {"reconnect_factor": 0.5},
        {"reconnect_max": 0.01},
        {"ping_interval": -1.0},
    ],
)
def test_settings_that_cannot_work_are_refused(changes):
    with pytest.raises(ValueError):
        settings(**changes)


def test_a_line_that_the_box_sends_is_queued_with_its_arrival_time(box):
    link = BoxLink(settings(url=f"ws://127.0.0.1:{box.port}/power_box"))
    link.start()
    try:
        until(lambda: box.clients, "the connection")
        before = time.monotonic()
        box.send("PB1,0*00")
        taken = []
        until(lambda: taken.extend(link.lines()) or taken, "the line")
    finally:
        link.stop()
    assert taken[0][0] == b"PB1,0*00"
    assert before <= taken[0][1] <= time.monotonic()


def test_the_link_connects_again_after_the_box_stops_and_starts(box):
    link = BoxLink(settings(url=f"ws://127.0.0.1:{box.port}/power_box"))
    link.start()
    try:
        until(lambda: link.connected, "the first connection")
        box.stop()
        until(lambda: not link.connected, "the drop")
        box.start()  # the same port
        until(lambda: link.connected, "the second connection")
    finally:
        link.stop()


def test_a_box_that_is_not_there_is_retried_and_the_reason_is_kept():
    unused = OneBox()
    unused.start()
    unused.stop()  # the port is free again
    link = BoxLink(settings(url=f"ws://127.0.0.1:{unused.port}/power_box"))
    link.start()
    try:
        until(lambda: link.last_error, "the reason")
        assert not link.connected
    finally:
        link.stop()


def test_stop_ends_the_thread_even_while_it_waits_to_retry():
    link = BoxLink(
        settings(url="ws://127.0.0.1:9/power_box", reconnect_first=30.0, reconnect_max=30.0)
    )
    link.start()
    until(lambda: link.last_error, "the first failure")
    started = time.monotonic()
    link.stop()
    assert time.monotonic() - started < 2.0
