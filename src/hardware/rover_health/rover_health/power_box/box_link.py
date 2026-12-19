"""The WebSocket link to the power box ESP32: connects, reconnects, hands over its lines.

Plain Python, no ROS. The client runs in its own thread, so a node that polls `lines()` is never
held up by a slow connect. The box only sends: nothing is ever written to it.
"""

import asyncio
import queue
import threading
import time
from dataclasses import dataclass

import websockets


@dataclass(frozen=True)
class BoxLinkSettings:
    """Where the box is and how the client keeps the link, from configs/health/power_box.yaml."""

    url: str  # ws://<address>/<path>
    reconnect_first: float  # s, wait before the first retry after a drop
    reconnect_max: float  # s, the wait never grows past this
    reconnect_factor: float  # the wait is multiplied by this after each failed try
    ping_interval: float  # s, between pings; a box that stops answering is dropped
    ping_timeout: float  # s, how long a ping may stay unanswered

    def __post_init__(self):
        if not self.url.startswith(("ws://", "wss://")):
            raise ValueError(f"url must start with ws://, got '{self.url}'")
        for name in ("reconnect_first", "reconnect_max", "ping_interval", "ping_timeout"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive, got {getattr(self, name)}")
        if self.reconnect_factor < 1.0:
            raise ValueError(f"reconnect_factor must be at least 1, got {self.reconnect_factor}")
        if self.reconnect_max < self.reconnect_first:
            raise ValueError("reconnect_max must not be below reconnect_first")


class Backoff:
    """The wait before each retry: first, then growing by the factor up to the maximum.

    Example:
        >>> wait = Backoff(1.0, 4.0, 2.0)
        >>> [wait.next() for _ in range(4)]
        [1.0, 2.0, 4.0, 4.0]
    """

    def __init__(self, first, maximum, factor):
        self._first, self._maximum, self._factor = first, maximum, factor
        self._next = first

    def next(self):
        """The wait for this retry, in seconds."""
        wait = self._next
        self._next = min(self._maximum, self._next * self._factor)
        return wait

    def reset(self):
        """Start again from the first wait, after the link worked."""
        self._next = self._first


class BoxLink:
    """A client that keeps one WebSocket to the box and queues what it sends.

    Example:
        link = BoxLink(settings)
        link.start()
        for line, arrived in link.lines():  # bytes, time.monotonic() of the arrival
            ...
        link.stop()
    """

    def __init__(self, settings):
        self._settings = settings
        self._queue = queue.SimpleQueue()
        self._connected = threading.Event()
        self._stopping = threading.Event()
        self._thread = threading.Thread(target=self._run_thread, name="box_link", daemon=True)
        self._loop = None
        self._task = None
        self.last_error = ""  # why the last try failed, for the log

    @property
    def connected(self):
        """True while the WebSocket is open."""
        return self._connected.is_set()

    def start(self):
        """Begin connecting. Returns at once."""
        self._thread.start()

    def lines(self):
        """The lines that arrived since the last call, as (bytes, arrival time) pairs."""
        taken = []
        while True:
            try:
                taken.append(self._queue.get_nowait())
            except queue.Empty:
                return taken

    def stop(self):
        """Close the link and end the thread."""
        self._stopping.set()
        loop, task = self._loop, self._task
        if loop is not None and task is not None:
            loop.call_soon_threadsafe(task.cancel)
        if self._thread.is_alive():
            self._thread.join(timeout=5.0)

    def _run_thread(self):
        self._loop = asyncio.new_event_loop()
        self._task = self._loop.create_task(self._keep())
        try:
            self._loop.run_until_complete(self._task)
        except asyncio.CancelledError:
            pass
        finally:
            self._loop.close()

    async def _keep(self):
        s = self._settings
        backoff = Backoff(s.reconnect_first, s.reconnect_max, s.reconnect_factor)
        while not self._stopping.is_set():
            try:
                async with websockets.connect(
                    s.url, ping_interval=s.ping_interval, ping_timeout=s.ping_timeout
                ) as link:
                    self._connected.set()
                    backoff.reset()
                    self.last_error = ""
                    async for message in link:
                        data = message if isinstance(message, bytes) else message.encode()
                        self._queue.put((data, time.monotonic()))
            except (OSError, websockets.WebSocketException, TimeoutError) as why:
                self.last_error = f"{type(why).__name__}: {why}"
            self._connected.clear()
            await asyncio.sleep(backoff.next())
