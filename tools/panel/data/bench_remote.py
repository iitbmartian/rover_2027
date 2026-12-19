"""The dashboard's bench, asked over its server: with `rover up` open on this laptop, the panel and
the web page show and command the boards through the same program. No ROS and no Textual."""

import json
import urllib.error
import urllib.request

PAGE = "panel"  # the name of the panel's Bench, beside the dashboard's
WAIT = 0.4  # s for an answer: the screen stands still for that long


class RemoteBench:
    """The calls of BenchSession, answered by the server of `rover up`. ValueError with the reason
    when it refuses or does not answer.

    Example:
        RemoteBench(8766, token).poll("duty")["boards"]["fl"]["lines"]
    """

    def __init__(self, port, token, wait=WAIT):
        self._base, self._token, self._wait = f"http://127.0.0.1:{port}/api/bench", token, wait
        # no proxy: the server is on this laptop
        self._open = urllib.request.build_opener(urllib.request.ProxyHandler({})).open

    def poll(self, mode, page=PAGE):
        return self._ask(f"?mode={mode}&page={page}")

    def run(self, board, values, seconds=None, page=PAGE):
        self._ask("/run", board=board, values=values, seconds=seconds, page=page)

    def stop(self, board):
        self._ask("/stop", board=board)

    def stop_all(self):
        self._ask("/stop", board=None)

    def leave(self, page=PAGE):
        self._ask("/leave", page=page)

    def _ask(self, path, **body):
        data = json.dumps(body).encode() if body else None
        headers = {"X-Rover-Token": self._token, "Content-Type": "application/json"}
        request = urllib.request.Request(self._base + path, data, headers)
        try:
            with self._open(request, timeout=self._wait) as reply:
                return json.load(reply)
        except urllib.error.HTTPError as error:
            raise ValueError(self._words(error)) from None
        except OSError as error:
            raise ValueError(f"the dashboard's server does not answer: {error}") from None

    @staticmethod
    def _words(error):
        try:
            return json.load(error)["error"]
        except (ValueError, KeyError, TypeError):
            return f"the dashboard's server answered {error.code}"


class BenchChoice:
    """The bench the panel uses now: the dashboard's when `rover up` runs here on the same ROS
    domain, else the panel's own. Two senders would refuse each other's commands.

    find(): the ServerAddress or None. own(): the panel's BenchSession, ValueError without one.

    Example:
        BenchChoice(ServerFile().read, lambda: ros.bench, domain=10).now().poll("duty")
    """

    def __init__(self, find, own, domain):
        self._find, self._own, self._domain = find, own, str(domain)
        self._address = self._remote = None

    @property
    def shared(self):
        """True while the dashboard's bench is used."""
        return self._remote is not None

    def now(self):
        address = self._find()
        if address is None or address.sim or str(address.domain) != self._domain:
            self._address = self._remote = None
            return self._own()
        if address != self._address:
            self._close_own()
            self._address = address
            self._remote = RemoteBench(address.port, address.token)
        return self._remote

    def _close_own(self):
        try:
            self._own().shut()
        except ValueError:  # no ROS here: the dashboard's bench works without it
            pass
