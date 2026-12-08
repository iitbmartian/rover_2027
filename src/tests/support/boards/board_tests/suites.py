"""The settings, frames and build tests of a board.

Each file of a board's suite holds one subclass:

    import pytest
    from board_tests.suites import SettingsSuite

    pytestmark = pytest.mark.ros


    class TestSettings(SettingsSuite):
        name = "wrist"
"""

import shutil
import subprocess

import pytest

from board_tests.codec import REPO, Layout, RosCodec
from board_tests.compiler import require
from board_tests.host import HostBoard
from board_tests.manifest import Catalogue
from board_tests.settings import SettingsCheck


class BoardSuite:
    name = ""  # the board's folder
    catalogue = Catalogue.of_repository(REPO)
    root = REPO  # where the paths of board.yaml start

    @property
    def board(self):
        return self.catalogue.board(self.name)

    def layout(self, message):
        return Layout.of(self.board, self.root, message)


class SettingsSuite(BoardSuite):
    def test_header_board_yaml_and_ros_yaml_agree(self):
        assert SettingsCheck(self.board, self.root).problems() == []


class BuildSuite(BoardSuite):
    def test_the_board_project_compiles(self, tmp_path):
        command = [a.replace("{out}", str(tmp_path)) for a in self.board.build]
        assert command, "board.yaml has no build command"
        require(shutil.which(command[0]), f"no {command[0]}", "BOARD_BUILD_REQUIRED")
        done = subprocess.run(command, cwd=self.board.folder, capture_output=True, text=True)
        assert done.returncode == 0, done.stdout + done.stderr


class FramesSuite(BoardSuite):
    @pytest.fixture(scope="class")
    def both(self):
        return HostBoard(self.board), RosCodec()

    def cases(self, to):
        """(layout, values): all zero, then every field at each of its edges."""
        for message in self.board.messages:
            layout = self.layout(message)
            if layout.to != to:
                continue
            yield layout, [0.0] * len(layout.fields)
            for index, field in enumerate(layout.fields):
                for edge in field.edges():
                    values = [0.0] * len(layout.fields)
                    values[index] = edge
                    yield layout, values

    def test_the_board_reads_what_ros_writes(self, both):
        host, codec = both
        for layout, values in self.cases("board"):
            data = codec.encode(layout, values)
            read = host.decode(layout.name, data, len(values))
            assert read == pytest.approx(values), f"{layout.name} {data.hex()}"

    def test_the_board_refuses_a_wrong_length(self, both):
        host, _ = both
        for layout, values in self.cases("board"):
            for length in {max(layout.length - 1, 0), layout.length + 1} - {layout.length}:
                read = host.decode(layout.name, bytes(length), len(values))
                assert read is None, f"{layout.name} took {length} bytes"

    def test_ros_reads_what_the_board_writes(self, both):
        host, codec = both
        for layout, values in self.cases("ros"):
            data = host.encode(layout.name, values)
            assert data == codec.encode(layout, values), f"{layout.name} {values}"
            assert codec.decode(layout, data) == pytest.approx(values)
