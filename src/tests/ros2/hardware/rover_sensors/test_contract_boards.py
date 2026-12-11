# The sensor node of each board against its entries (by: <board>) of contract.yaml.
import pytest
from board_node import SHARE, BoardNode
from configs_values import CONFIG
from rover_test_utils import Probe, contract_problems, load_contract

pytestmark = pytest.mark.ros


@pytest.mark.limit(30)
@pytest.mark.parametrize("board", [n.name for n in CONFIG.nodes])
def test_the_node_of_each_board_matches_the_contract(ros, board):
    contract = load_contract(SHARE / "contract.yaml", by=board)
    node = BoardNode(board)
    watcher = Probe("contract_watcher")
    with ros.running(watcher), node.process() as process:
        problems = contract_problems(watcher, contract, [node.name], timeout=15)
        assert problems == [], process.output()
