"""The .deb files apt has no source for: pinned by hash, for rover setup and the CI image."""

import hashlib
import sys
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools"))
import debs  # noqa: E402

CONTENT = b"a package"
HASH = hashlib.sha256(CONTENT).hexdigest()


def entry(tmp_path, sha256=HASH):
    (tmp_path / "pkg_1.0_amd64.deb").write_bytes(CONTENT)
    url = (tmp_path / "pkg_1.0_{arch}.deb").as_uri().replace("%7B", "{").replace("%7D", "}")
    return {"version": "1.0", "url": url, "sha256": {"amd64": sha256}}


class Machine:
    """Stands in for dpkg and apt."""

    def __init__(self, installed=""):
        self.installed, self.ran = installed, []

    def arch(self):
        return "amd64"

    def version(self, name):
        return self.installed

    def install(self, path):
        self.ran.append(Path(path).read_bytes())


def test_a_missing_package_is_fetched_checked_and_installed(tmp_path):
    machine = Machine()
    debs.Deb("pkg", entry(tmp_path)).ensure(machine)
    assert machine.ran == [CONTENT]


def test_the_pinned_version_already_there_is_left_alone(tmp_path):
    machine = Machine(installed="1.0")
    debs.Deb("pkg", entry(tmp_path)).ensure(machine)
    assert machine.ran == []


def test_a_file_with_another_hash_is_never_installed(tmp_path):
    machine = Machine()
    with pytest.raises(SystemExit, match="SHA256"):
        debs.Deb("pkg", entry(tmp_path, sha256="0" * 64)).ensure(machine)
    assert machine.ran == []


def test_the_radio_bridge_is_pinned_for_both_cpu_types():
    config = yaml.safe_load((REPO / "tools" / "config.yaml").read_text(encoding="utf-8"))
    bridge = config["setup"]["debs"]["zenoh-bridge-ros2dds"]
    assert bridge["version"] == "1.10.2" and "{arch}" in bridge["url"]
    assert set(bridge["sha256"]) == {"amd64", "arm64"}
    assert all(len(h) == 64 and int(h, 16) >= 0 for h in bridge["sha256"].values())


def test_a_newer_version_already_there_is_replaced_by_the_pinned_one(monkeypatch):
    ran = []
    monkeypatch.setattr(debs.subprocess, "run", lambda command, **kw: ran.append(command))
    debs.Machine().install(Path("/tmp/pkg.deb"))
    assert "--allow-downgrades" in ran[0] and ran[0][-1] == "/tmp/pkg.deb"


@pytest.mark.parametrize(
    "dpkg,version", [("installed 1.0", "1.0"), ("config-files 1.0", ""), ("", "")]
)
def test_only_an_installed_package_has_a_version(monkeypatch, dpkg, version):
    # a removed package keeps its config files, and dpkg still names its version
    monkeypatch.setattr(debs.Machine, "_output", staticmethod(lambda command: dpkg))
    assert debs.Machine().version("pkg") == version
