"""The dependency image: which files key it, and which image a CI test job runs in."""

import sys
from pathlib import Path

import pytest
import yaml
from tree import write

pytestmark = pytest.mark.unit

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "docker"))
import ci_image  # noqa: E402

CONFIG = (
    "setup:\n  apt: [git-lfs, python3-yaml]\n  developer_apt: [pipx]\n"
    "  debs: {pkg: {version: '1'}}\n"
)


def tree(tmp_path, extra=None):
    files = {
        "docker/Dockerfile.ci": "FROM x\n",
        "deps/a.repos": "repositories: {}\n",
        "tools/config.yaml": CONFIG,
        "tools/debs.py": "print()\n",
        "src/a/package.xml": "<package/>\n",
        "src/tests/tools/run/gate.py": "",
        "README.md": "",
    }
    return write(tmp_path, {**files, **(extra or {})})


def listing(repo):
    found = (p.relative_to(repo).as_posix() for p in repo.rglob("*") if p.is_file())
    return sorted(found)


@pytest.mark.parametrize(
    "name,changes",
    [
        ("docker/Dockerfile.ci", True),
        ("deps/a.repos", True),
        ("src/a/package.xml", True),
        ("tools/debs.py", True),
        ("src/tests/tools/run/gate.py", False),
        ("README.md", False),
    ],
)
def test_what_changes_the_hash(tmp_path, name, changes):
    repo = tree(tmp_path)
    before = ci_image.input_hash(repo, listing(repo))
    path = repo / name
    path.write_text(path.read_text() + "\n# changed\n")
    assert (ci_image.input_hash(repo, listing(repo)) != before) is changes


def test_only_the_package_lists_of_the_settings_changes_the_hash(tmp_path):
    repo = tree(tmp_path)
    before = ci_image.input_hash(repo, listing(repo))
    write(repo, {"tools/config.yaml": CONFIG + "panel:\n  theme: dark\n"})
    assert ci_image.input_hash(repo, listing(repo)) == before
    for old, new in (("git-lfs", "git-lfs, ccache"), ("version: '1'", "version: '2'")):
        write(repo, {"tools/config.yaml": CONFIG.replace(old, new)})
        assert ci_image.input_hash(repo, listing(repo)) != before


def test_line_endings_do_not_change_the_hash(tmp_path):
    repo = tree(tmp_path)
    path = repo / "src/a/package.xml"
    path.write_bytes(b"<package/>\n")
    before = ci_image.input_hash(repo, listing(repo))
    path.write_bytes(b"<package/>\r\n")
    assert ci_image.input_hash(repo, listing(repo)) == before


def test_a_new_package_changes_the_hash(tmp_path):
    repo = tree(tmp_path)
    before = ci_image.input_hash(repo, listing(repo))
    write(repo, {"src/b/package.xml": "<package/>\n"})
    assert ci_image.input_hash(repo, listing(repo)) != before


def test_the_context_holds_the_inputs_and_the_apt_list(tmp_path):
    repo = tree(tmp_path)
    out = tmp_path / "ctx"
    ci_image.write_context(repo, listing(repo), out)
    assert (out / "apt.txt").read_text().split() == ["git-lfs", "python3-yaml"]
    assert b"\r" not in (out / "apt.txt").read_bytes()  # apt reads a CR as part of the name
    assert (out / "manifests/src/a/package.xml").is_file()
    assert (out / "debs.py").read_text() == "print()\n"
    assert yaml.safe_load((out / "debs.yaml").read_text()) == {
        "setup": {"debs": {"pkg": {"version": "1"}}}
    }
    assert (out / "deps/a.repos").is_file()
    assert not (out / "src").exists()


def test_the_built_image_is_used_when_it_exists():
    chosen = ci_image.choose("ghcr.io/o/r/ci", "abc", lambda ref: True)
    assert chosen == ("ghcr.io/o/r/ci:abc", "image")


def test_a_missing_image_falls_back_to_the_base_and_setup():
    # a pull request that changes an input has a new hash, so its image was never pushed
    chosen = ci_image.choose("ghcr.io/o/r/ci", "abc", lambda ref: False)
    assert chosen == (ci_image.BASE, "base")


def test_the_base_is_pinned_by_digest_in_the_dockerfile():
    dockerfile = Path(ci_image.__file__).with_name("Dockerfile.ci").read_text(encoding="utf-8")
    assert f"FROM {ci_image.BASE}" in dockerfile
    assert "@sha256:" in ci_image.BASE


def test_the_image_installs_the_pinned_packages():
    dockerfile = Path(ci_image.__file__).with_name("Dockerfile.ci").read_text(encoding="utf-8")
    assert "python3 /tmp/image/debs.py /tmp/image/debs.yaml" in dockerfile
