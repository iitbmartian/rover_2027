"""Fetching the coverage of main tells "there is none yet" apart from "the lookup failed"."""

import pytest
from baseline_fetch import BaselineFetch, LookupFailed, Reply

pytestmark = pytest.mark.unit

NO_ARTIFACT = Reply(1, "", "no valid artifacts found to download")


class FakeGh:
    def __init__(self, listed, downloads=()):
        self.commands = []
        self._replies = [listed, *downloads]

    def __call__(self, command):
        self.commands.append(command)
        return self._replies.pop(0)


def fetch(gh):
    return BaselineFetch(gh, "baseline").run()


def test_the_runs_of_pushes_to_main_are_asked_for():
    gh = FakeGh(Reply(0, "", ""))
    fetch(gh)
    command = gh.commands[0]
    assert command[:3] == ["gh", "run", "list"]
    for option, value in (("--branch", "main"), ("--event", "push"), ("--limit", "10")):
        assert command[command.index(option) + 1] == value


def test_no_run_of_main_means_no_baseline_yet():
    assert fetch(FakeGh(Reply(0, "\n", ""))) is None


def test_the_newest_run_with_the_artifact_is_used():
    gh = FakeGh(Reply(0, "7\n6\n", ""), [NO_ARTIFACT, Reply(0, "", "")])
    assert fetch(gh) == "6"


def test_runs_without_the_artifact_mean_no_baseline_yet():
    assert fetch(FakeGh(Reply(0, "7\n", ""), [NO_ARTIFACT])) is None


@pytest.mark.parametrize(
    "gh",
    [
        FakeGh(Reply(1, "", "unknown flag")),
        FakeGh(Reply(0, "7\n", ""), [Reply(1, "", "HTTP 403")]),
    ],
)
def test_a_failing_command_is_not_a_missing_baseline(gh):
    with pytest.raises(LookupFailed):
        fetch(gh)
