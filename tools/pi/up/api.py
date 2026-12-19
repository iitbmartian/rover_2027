"""The small HTTP server between the dashboard page and rover_up.py. This laptop only. No ROS.

It can move the rover, so it listens on 127.0.0.1 alone and wants the token of this run in every
request. The page itself may be open to the network; other devices never get the token.
"""

import hmac
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from up.bench_session import WEB
from up.jobs import Busy

LARGEST_BODY = 10_000  # bytes


class Refused(Exception):
    """An answer other than 200."""

    def __init__(self, code, words):
        super().__init__(words)
        self.code = code


class Routes:
    """Turns a request into a call. services: what each path needs, see rover_up.py.

    Example:
        Routes(services).answer("GET", "/api/state", {}, {})
    """

    def __init__(self, services):
        self._s = services
        self._routes = {
            ("GET", "/api/state"): lambda q, b: self._s.state(),
            ("POST", "/api/action"): self._action,
            ("GET", "/api/live"): lambda q, b: self._s.live_view(),
            ("POST", "/api/live/compare"): lambda q, b: self._s.compare_live(),
            ("POST", "/api/live/apply"): lambda q, b: self._s.live().apply_all() and {},
            ("POST", "/api/live/undo"): lambda q, b: self._s.live().undo(b.get("save")) and {},
            ("POST", "/api/brake"): lambda q, b: {
                "message": self._s.brake(self._flag(b, "engage"))
            },
            ("POST", "/api/drive"): self._drive,
            ("POST", "/api/drive/mode"): lambda q, b: self._s.drive().choose_mode(
                self._text(b, "mode")
            ),
            ("POST", "/api/input"): lambda q, b: self._s.use_joystick(self._flag(b, "joystick")),
            ("POST", "/api/nav/goal"): lambda q, b: self._s.nav().goal(b.get("point")),
            ("POST", "/api/nav/route"): lambda q, b: self._s.nav().route(b.get("points")),
            ("POST", "/api/nav/cancel"): lambda q, b: {"cancelled": self._s.nav().cancel()},
            ("POST", "/api/live/save"): lambda q, b: self._s.save_live(),
            ("GET", "/api/params"): lambda q, b: self._s.page().view(),
            ("POST", "/api/params/apply"): lambda q, b: self._results(self._s.page().apply, b),
            ("POST", "/api/params/save"): lambda q, b: self._results(self._s.page().save, b),
            ("POST", "/api/params/restart"): lambda q, b: self._results(self._s.page().restart, b),
            ("GET", "/api/bench"): lambda q, b: self._s.bench().poll(
                q.get("mode", ""), q.get("page", WEB)
            ),
            ("POST", "/api/bench/run"): self._run,
            ("POST", "/api/bench/stop"): self._stop,
            ("POST", "/api/bench/leave"): lambda q, b: self._s.bench().leave(self._page(b)),
            ("POST", "/api/bench/check"): lambda q, b: self._s.check_sensors(b.get("board")),
        }

    def answer(self, method, path, query, body):
        route = self._routes.get((method, path))
        if route is None:
            raise Refused(404, f"no {method} {path}")
        try:
            return route(query, body) or {}
        except Busy as busy:
            raise Refused(409, str(busy)) from None
        except ValueError as problem:
            raise Refused(400, str(problem)) from None

    @staticmethod
    def _results(action, body):
        return {"results": action(body.get("changes"))}

    @staticmethod
    def _flag(body, name):
        if not isinstance(body.get(name), bool):
            raise ValueError(f"{name} is true or false")
        return body[name]

    @staticmethod
    def _text(body, name):
        if not isinstance(body.get(name), str):
            raise ValueError(f"{name} is a word")
        return body[name]

    @classmethod
    def _page(cls, body):
        """The Bench screen that asks: the dashboard unless it says."""
        return cls._text({"page": WEB, **body}, "page")

    @staticmethod
    def _number(body, name, optional=False):
        value = body.get(name)
        if value is None and optional:
            return None
        if isinstance(value, bool) or not isinstance(value, int | float):
            raise ValueError(f"{name} is not a number")
        return float(value)

    def _action(self, query, body):
        if body.get("action") == "can":
            self._s.act_on_can(body.get("verb"), body.get("board"))
        else:
            self._s.act(body.get("action"))

    def _drive(self, query, body):
        boost, stop = self._flag(body, "boost"), self._flag(body, "stop")
        return self._s.drive().hold(body.get("keys"), boost, self._number(body, "scale"), stop)

    def _run(self, query, body):
        values = body.get("values")
        if not isinstance(values, dict):
            raise ValueError("values is the number of each box")
        numbers = {name: self._number(values, name) for name in values}
        seconds = self._number(body, "seconds", optional=True)
        self._s.bench().run(body.get("board"), numbers, seconds, self._page(body))

    def _stop(self, query, body):
        bench, board = self._s.bench(), body.get("board")
        bench.stop_all() if board is None else bench.stop(board)


class ApiServer(ThreadingHTTPServer):
    """Serves Routes on 127.0.0.1 to the page at one of `origins`, with the token."""

    daemon_threads = True

    def __init__(self, port, token, origins, routes):
        self.token, self.origins, self.routes = token, origins, routes
        super().__init__(("127.0.0.1", port), _Handler)
        port = self.server_address[1]
        self.names = (f"127.0.0.1:{port}", f"localhost:{port}")


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        """Quiet: the page polls five times a second."""

    def _allowed(self):
        # another web site in the same browser must not reach this, also not by a renamed host
        if self.headers.get("Host") not in self.server.names:
            raise Refused(403, "wrong host")
        if self.headers.get("Origin", self.server.origins[0]) not in self.server.origins:
            raise Refused(403, "wrong page")

    def _body(self):
        length = self.headers.get("Content-Length") or "0"
        if not length.isdigit() or int(length) > LARGEST_BODY:
            raise Refused(413, "too long")
        try:
            body = json.loads(self.rfile.read(int(length)) or b"{}")
        except ValueError:
            raise Refused(400, "not JSON") from None
        if not isinstance(body, dict):
            raise Refused(400, "not a JSON object")
        return body

    def _serve(self, method):
        try:
            self._allowed()
            given = self.headers.get("X-Rover-Token", "").encode()
            if not hmac.compare_digest(given, self.server.token.encode()):
                raise Refused(401, "this page is from an earlier `rover up`: open the new address")
            url = urlsplit(self.path)
            query = {k: v[-1] for k, v in parse_qs(url.query).items()}
            body = self._body() if method == "POST" else {}
            code, answer = 200, self.server.routes.answer(method, url.path, query, body)
        except Refused as refused:
            code, answer = refused.code, {"error": str(refused)}
        except Exception as error:  # shown on the page
            code, answer = 500, {"error": f"{type(error).__name__}: {error}"}
        self._reply(code, json.dumps(answer).encode())

    def _reply(self, code, data=b""):
        self.send_response(code)
        origin = self.headers.get("Origin")
        if origin in self.server.origins:
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Rover-Token")
            self.send_header("Access-Control-Allow-Methods", "GET, POST")
            self.send_header("Vary", "Origin")
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        self._serve("GET")

    def do_POST(self):
        self._serve("POST")

    def do_OPTIONS(self):
        self._reply(204)
