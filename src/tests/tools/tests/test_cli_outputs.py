"""Files a command writes in the container come back to the Windows checkout."""

import sys
from pathlib import Path, PureWindowsPath

import pytest
from rover_cli.app import App
from rover_cli.commands.quality.report import SimRun

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "src" / "tests" / "tools" / "local"))
from output_fetch import OutputFetch  # noqa: E402


def test_windows_asks_for_the_report_and_the_bags(capsys):
    App(REPO, "nt").run(["--dry-run", "test", "sim", "--report"])
    line = capsys.readouterr().out.strip()
    assert line.endswith(
        "run --fetch test-results/sim_report.md bags --host-variable ROVER_HOST_REPO"
        " -- ./rover test sim --report"
    )


def test_the_host_folders_of_the_outputs_are_mounted(tmp_path):
    fetch = OutputFetch(tmp_path, ["test-results/sim_report.md", "bags"], "HOST")
    options = fetch.options()
    assert f"{tmp_path / 'test-results'}:/host/test-results" in options
    assert f"{tmp_path / 'bags'}:/host/bags" in options
    assert f"HOST={tmp_path}" in options
    assert (tmp_path / "test-results").is_dir() and (tmp_path / "bags").is_dir()


def test_the_command_is_wrapped_with_the_paths_before_it(tmp_path):
    words = OutputFetch(tmp_path, ["bags"], "HOST").wrap(["./rover", "bag", "record"])
    assert words[:2] == ["bash", "-c"]
    assert words[-5:] == ["1", "bags", "./rover", "bag", "record"]


def test_without_outputs_the_container_run_is_unchanged(tmp_path):
    fetch = OutputFetch(tmp_path, [], None)
    assert fetch.options() == [] and fetch.wrap(["ls"]) == ["ls"]


@pytest.mark.parametrize(
    "host,expected",
    [
        (r"E:\rover", str(PureWindowsPath(r"E:\rover\test-results\sim_report.md"))),
        (None, str(Path("test-results", "sim_report.md"))),
    ],
)
def test_the_report_is_announced_where_the_person_finds_it(monkeypatch, host, expected):
    monkeypatch.delenv("ROVER_HOST_REPO", raising=False)
    if host:
        monkeypatch.setenv("ROVER_HOST_REPO", host)
    context = App(REPO, "posix")._context(dry_run=True)
    target = REPO / "test-results" / "sim_report.md"
    assert SimRun(context, None).shown(target) == expected
