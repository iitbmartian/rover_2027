"""The file with the address of the dashboard's server: private, and gone with its program."""

import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools" / "pi"))
from up.server_file import ServerAddress, ServerFile

pytestmark = pytest.mark.unit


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
