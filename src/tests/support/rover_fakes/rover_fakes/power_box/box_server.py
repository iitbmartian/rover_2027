"""A WebSocket server that stands in for the power box ESP32: it sends the lines it is given.

Plain Python, no ROS. Like the real box it serves one path, accepts several clients, sends to all of
them and reads nothing. It runs in its own thread, so a node or a test can call `send` from
anywhere, and `stop` then `start` again on the same port to play a box that drops and comes back.
"""

import asyncio
import threading

import websockets


class BoxServer:
    """Serves `path` on `host`:`port`. Port 0 takes a free port, found in `port` after `start`.

    Example:
        server = BoxServer("127.0.0.1", 0, "/power_box")
        server.start()
        server.send(b"PB1,0,...*2A")  # every connected client gets it
        server.stop()
    """

    def __init__(self, host, port, path):
        self.host, self.port, self._path = host, port, path
        self._clients = set()
        self._loop = None
        self._thread = None
        self._ready = threading.Event()
        self._failure = None

    @property
    def clients(self):
        """How many clients are connected now."""
        return len(self._clients)

    def start(self):
        """Open the port. Returns when it listens, or raises what stopped it."""
        self._ready.clear()
        self._failure = None
        self._thread = threading.Thread(target=self._run, name="box_server", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=5.0):
            raise TimeoutError("the box server did not start in 5 s")
        if self._failure is not None:
            raise self._failure

    def send(self, line):
        """Send `line` (bytes) to every client. Nobody connected: nothing happens, as on the box."""
        loop = self._loop
        if loop is None:
            return
        text = line.decode("ascii")
        for client in list(self._clients):
            asyncio.run_coroutine_threadsafe(self._send_to(client, text), loop)

    def stop(self):
        """Close the port and every connection."""
        loop = self._loop
        if loop is not None and loop.is_running():
            loop.call_soon_threadsafe(self._stopped.set)
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._loop = None

    @staticmethod
    async def _send_to(client, text):
        try:
            await client.send(text)
        except websockets.ConnectionClosed:
            pass

    def _run(self):
        loop = asyncio.new_event_loop()
        self._loop = loop
        try:
            loop.run_until_complete(self._serve())
        except OSError as why:
            self._failure = why
            self._ready.set()
        finally:
            loop.close()

    async def _serve(self):
        self._stopped = asyncio.Event()
        async with websockets.serve(self._handle, self.host, self.port) as server:
            self.port = server.sockets[0].getsockname()[1]
            self._ready.set()
            await self._stopped.wait()
            # websockets 10 (Ubuntu 24.04) on Python 3.12 waits for the clients to leave before it
            # disconnects them, so it would never stop: take no new client, then close the others
            server.close()
            await asyncio.sleep(0)
            await asyncio.gather(*(c.close(code=1001) for c in list(self._clients)))
        self._clients.clear()

    async def _handle(self, client, path=None):
        if path is None:  # websockets 14 has request.path, the older legacy server has path
            request = getattr(client, "request", None)
            path = request.path if request is not None else client.path
        if path != self._path:
            await client.close(code=1008)  # only the one path is served
            return
        self._clients.add(client)
        try:
            async for _ in client:  # the box takes no commands: what a client says is dropped
                pass
        finally:
            self._clients.discard(client)
