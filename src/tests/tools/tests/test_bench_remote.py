"""The panel on the dashboard's bench: what it asks the server and which bench it uses. No ROS."""

import os
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from up.api import ApiServer, Routes
from up.server_file import ServerAddress, ServerFile

from panel.data.bench_remote import BenchChoice, RemoteBench

pytestmark = pytest.mark.unit


class Session:
    """Keeps what the server was asked."""

    def __init__(self):
        self.calls = []

    def poll(self, *words):
        self.calls.append(("poll", *words))
        return {"boards": {}}

    def run(self, board, values, seconds, page):
        if board == "fr":
            raise ValueError("the dashboard runs fr now: stop it first")
        self.calls.append(("run", board, values, seconds, page))

    def stop(self, board):
        self.calls.append(("stop", board))

    def stop_all(self):
        self.calls.append(("stop_all",))

    def leave(self, page):
        self.calls.append(("leave", page))


@pytest.fixture
def served():
    session = Session()
    server = ApiServer(
        0, "secret", ("http://localhost:1",), Routes(SimpleNamespace(bench=lambda: session))
    )
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield session, server.server_address[1]
    server.shutdown()
    server.server_close()


def test_every_call_reaches_the_dashboards_bench(served):
    session, port = served
    bench = RemoteBench(port, "secret")
    assert bench.poll("duty") == {"boards": {}}
    bench.run("fl", {"drive": 0.1}, 2.0)
    bench.stop("fl")
    bench.stop_all()
    bench.leave()
    assert session.calls == [
        ("poll", "duty", "panel"),
        ("run", "fl", {"drive": 0.1}, 2.0, "panel"),
        ("stop", "fl"),
        ("stop_all",),
        ("leave", "panel"),
    ]


def test_a_refusal_keeps_its_words_and_a_dead_server_says_so(served):
    _, port = served
    with pytest.raises(ValueError, match="dashboard runs fr"):
        RemoteBench(port, "secret").run("fr", {"drive": 0.1}, 1.0)
    with pytest.raises(ValueError, match="earlier"):
        RemoteBench(port, "wrong").poll("duty")
    with pytest.raises(ValueError, match="does not answer"):
        RemoteBench(1, "secret").poll("duty")


def test_the_panel_takes_the_dashboards_bench_and_closes_its_own():
    here, shut = [None], []
    own = SimpleNamespace(shut=lambda: shut.append(True))
    choice = BenchChoice(lambda: here[0], lambda: own, 10)
    assert choice.now() is own and not choice.shared
    here[0] = ServerAddress(8766, "secret", 10, "", 1)
    remote = choice.now()
    assert isinstance(remote, RemoteBench) and shut == [True]
    assert choice.now() is remote and choice.shared
    here[0] = None
    assert choice.now() is own


@pytest.mark.parametrize(("domain", "sim"), [(42, ""), (10, "gazebo")])
def test_a_dashboard_of_another_rover_is_left_alone(domain, sim):
    address = ServerAddress(8766, "secret", domain, sim, 1)
    assert BenchChoice(lambda: address, lambda: "own", 10).now() == "own"


def test_the_address_is_private_and_ends_with_its_program(tmp_path):
    file = ServerFile(tmp_path / "config" / "server.json")
    assert file.read() is None
    file.write(ServerAddress(8766, "secret", 10, "", os.getpid()))
    assert file.read().token == "secret"
    assert (tmp_path / "config" / "server.json").stat().st_mode & 0o777 == 0o600
    file.remove(os.getpid() + 1)
    assert file.read() is not None
    file.remove(os.getpid())
    assert file.read() is None
    file.write(ServerAddress(8766, "secret", 10, "", 2**22 + 5))  # no such program
    assert file.read() is None
