"""The endpoint adds no topic of its own: the adapter is in rover_actuation (entries by: unity)."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_test_utils import Probe, contract_problems, load_contract

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_unity"))


def test_the_contract_lists_no_adapter_topics(ros):
    contract = load_contract(SHARE / "contract.yaml")
    assert not contract["subscribes"] and not contract["publishes"]
    watcher = Probe("contract_watcher")
    with ros.running(watcher):
        assert contract_problems(watcher, contract, ["unity_endpoint"], timeout=2) == []
