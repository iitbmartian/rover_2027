"""The panel asks rover_configs for the hash each CAN board should report, so the Hardware screen
can say which board is flashed with another configuration."""

from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[4]
REPORTING = ["fr", "fl", "br", "bl", "wrist", "base", "gripper"]


def test_the_hub_gives_the_hash_of_every_board_that_reports_one(monkeypatch):
    pytest.importorskip("yaml")
    monkeypatch.syspath_prepend(str(REPO / "src" / "config" / "rover_configs"))
    try:
        from panel.data.rover_hub import RoverHub
    except ImportError as error:  # tools/commands or app are not on the path here
        pytest.skip(str(error))
    from rover_configs import ConfigLoader
    from rover_configs.config_hash import ConfigHashes

    configs = ConfigLoader(REPO / "configs").load()
    monkeypatch.setattr(ConfigHashes, "installed", classmethod(lambda cls: cls(configs)))
    hashes = RoverHub._config_hashes()
    assert sorted(hashes) == sorted(REPORTING)
    assert hashes == ConfigHashes(configs).all()
