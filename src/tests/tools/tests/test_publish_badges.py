"""Publishing changes the badges branch alone, against a bare repository standing in for GitHub."""

import subprocess

import pytest
from publish_badges import BadgePublisher, PublishSettings, Refused

pytestmark = pytest.mark.unit

SETTINGS = PublishSettings.load()
ON_MAIN = {
    "GITHUB_EVENT_NAME": "push",
    "GITHUB_REF": "refs/heads/main",
    "GITHUB_REPOSITORY": SETTINGS.repository,
    "GITHUB_SHA": "abcdef0123",
}


def git(where, *words):
    command = ["git", "-c", "user.name=t", "-c", "user.email=t@example.com", *words]
    return subprocess.run(command, cwd=where, capture_output=True, text=True, check=True).stdout


class Remote:
    def __init__(self, root):
        self.bare = root / "remote.git"
        self.clone = root / "clone"
        git(root, "init", "-q", "--bare", str(self.bare))
        git(root, "clone", "-q", str(self.bare), str(self.clone))
        self.commit("main", "code.py")

    def commit(self, branch, name):
        git(self.clone, "checkout", "-q", "-B", branch)
        (self.clone / name).write_text("x\n")
        git(self.clone, "add", name)
        git(self.clone, "commit", "-q", "-m", name)
        git(self.clone, "push", "-q", "origin", branch)

    def branches(self):
        return git(self.bare, "for-each-ref", "--format=%(refname:short) %(objectname)").split("\n")

    def files(self):
        return git(self.bare, "ls-tree", "--name-only", "badges").split()


@pytest.fixture
def remote(tmp_path):
    return Remote(tmp_path)


@pytest.fixture
def rendered(tmp_path):
    folder = tmp_path / "out"
    folder.mkdir()
    for name in SETTINGS.files:
        (folder / name).write_text(f"{name} one\n")
    return folder


def publish(remote, rendered, env=ON_MAIN):
    return BadgePublisher(remote.clone, rendered, SETTINGS, env).run()


def test_the_first_publish_creates_a_branch_without_history(remote, rendered):
    before = remote.branches()
    publish(remote, rendered)
    assert remote.files() == sorted(SETTINGS.files)
    assert git(remote.bare, "rev-list", "--count", "badges").strip() == "1"
    assert [b for b in remote.branches() if not b.startswith("badges ")] == before
    assert git(remote.clone, "status", "--porcelain") == ""


def test_a_later_publish_adds_a_commit(remote, rendered):
    publish(remote, rendered)
    (rendered / "coverage.svg").write_text("two\n")
    publish(remote, rendered)
    assert git(remote.bare, "rev-list", "--count", "badges").strip() == "2"
    assert git(remote.bare, "show", "badges:coverage.svg") == "two\n"


def test_unchanged_numbers_add_no_commit(remote, rendered):
    publish(remote, rendered)
    assert "unchanged" in publish(remote, rendered)
    assert git(remote.bare, "rev-list", "--count", "badges").strip() == "1"


def test_a_branch_holding_other_files_is_left_alone(remote, rendered):
    remote.commit("badges", "notes.txt")
    before = remote.branches()
    with pytest.raises(Refused, match="notes.txt"):
        publish(remote, rendered)
    assert remote.branches() == before


@pytest.mark.parametrize(
    "change",
    [
        {"GITHUB_EVENT_NAME": "pull_request"},
        {"GITHUB_EVENT_NAME": "schedule"},
        {"GITHUB_REF": "refs/heads/reorg"},
        {"GITHUB_REPOSITORY": "someone/rover_2027"},
    ],
)
def test_anything_but_a_push_to_main_here_does_nothing(remote, rendered, change):
    before = remote.branches()
    assert "nothing published" in publish(remote, rendered, {**ON_MAIN, **change})
    assert remote.branches() == before


def test_a_missing_rendered_file_stops_the_publish(remote, rendered):
    (rendered / "coverage.svg").unlink()
    with pytest.raises(Refused, match="coverage.svg"):
        publish(remote, rendered)


def test_an_unreachable_remote_is_an_error_not_a_new_branch(remote, rendered):
    git(remote.clone, "remote", "set-url", "origin", str(remote.bare) + "-gone")
    with pytest.raises(Refused, match="ls-remote"):
        publish(remote, rendered)


def test_the_readme_points_at_the_published_files():
    readme = (SETTINGS.repo_root / "README.md").read_text(encoding="utf-8")
    raw = f"raw.githubusercontent.com/{SETTINGS.repository}/{SETTINGS.branch}/"
    assert raw + "coverage.svg" in readme and raw + "tests.svg" not in readme
    assert f"blob/{SETTINGS.branch}/coverage.md" in readme


def test_a_retired_badge_on_the_branch_is_removed(remote, rendered):
    publish(remote, rendered)
    git(remote.clone, "fetch", "-q", "origin", "badges")
    remote_name = SETTINGS.retired[0]
    git(remote.clone, "checkout", "-q", "-B", "badges", "origin/badges")
    (remote.clone / remote_name).write_text("old\n")
    git(remote.clone, "add", remote_name)
    git(remote.clone, "commit", "-q", "-m", "old badge")
    git(remote.clone, "push", "-q", "origin", "badges")
    git(remote.clone, "checkout", "-q", "main")
    (rendered / "coverage.svg").write_text("two\n")
    publish(remote, rendered)
    assert remote.files() == sorted(SETTINGS.files)
