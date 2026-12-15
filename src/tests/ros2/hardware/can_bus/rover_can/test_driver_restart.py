"""A restart value changed on an active can_bus: the node goes through its own lifecycle
transitions once and is active again. A refused value starts nothing. Tests that need the bus are
skipped where vcan0 does not exist."""

# ruff: noqa: F811  (the pytest fixtures are imported and then named as arguments)

import time

import pytest
from can_boards import SAFE_AT_START
from lifecycle_msgs.msg import State, TransitionEvent
from lifecycle_msgs.srv import GetState
from rover_test_utils import Probe, settle, wait_for
from test_can_bus import boards, running_node, state_of  # noqa: F401  (boards is a fixture)
from test_live_params import DRIVER_NODE, get_parameter, set_parameter

pytestmark = pytest.mark.ros

RESTART_DELAY = 0.5  # s, restart_delay of configs/can/driver.yaml
WHOLE_RESTART = [  # the states an active node reaches, in order
    State.PRIMARY_STATE_INACTIVE,  # deactivate
    State.PRIMARY_STATE_UNCONFIGURED,  # cleanup
    State.PRIMARY_STATE_INACTIVE,  # configure
    State.PRIMARY_STATE_ACTIVE,  # activate
]
PRIMARY = {
    State.PRIMARY_STATE_UNCONFIGURED,
    State.PRIMARY_STATE_INACTIVE,
    State.PRIMARY_STATE_ACTIVE,
}


def reached(probe):
    """The primary states the node reached since the messages were last cleared."""
    topic = f"{DRIVER_NODE}/transition_event"
    return [m.goal_state.id for m in probe.messages(topic) if m.goal_state.id in PRIMARY]


@pytest.mark.limit(60)
def test_a_changed_restart_value_restarts_the_driver_once_and_it_is_active_again(ros, boards):
    probe = Probe()
    probe.listen(f"{DRIVER_NODE}/transition_event", TransitionEvent)
    client = probe.create_client(GetState, f"{DRIVER_NODE}/get_state")
    with running_node(ros, probe) as (node, _):
        settle(0.3)
        probe.rx.clear()
        since = time.monotonic()
        # two changes within restart_delay share one restart
        assert set_parameter(probe, DRIVER_NODE, "rx_depth", 20).successful
        assert set_parameter(probe, DRIVER_NODE, "tx_depth", 2).successful
        wait_for(lambda: reached(probe) == WHOLE_RESTART, 15.0, "a whole restart")
        wait_for(lambda: state_of(probe, client) == State.PRIMARY_STATE_ACTIVE, 10.0, "active")
        settle(RESTART_DELAY * 3)
        assert reached(probe) == WHOLE_RESTART  # once, not twice
        assert node.alive(), node.output()
        assert get_parameter(probe, DRIVER_NODE, "rx_depth").integer_value == 20
        # the safe frames of the new start are on the bus
        for ident, data in SAFE_AT_START.items():
            boards.wait_for_frame(ident, data, since)


@pytest.mark.limit(60)
def test_a_bad_restart_value_is_refused_and_nothing_restarts(ros, boards):
    probe = Probe()
    probe.listen(f"{DRIVER_NODE}/transition_event", TransitionEvent)
    client = probe.create_client(GetState, f"{DRIVER_NODE}/get_state")
    with running_node(ros, probe) as (_node, _):
        settle(0.3)
        probe.rx.clear()
        depth = get_parameter(probe, DRIVER_NODE, "rx_depth").integer_value
        for name, value in (("rx_depth", 0), ("event_queue", -5), ("channel", "")):
            result = set_parameter(probe, DRIVER_NODE, name, value)
            assert not result.successful
            assert name in result.reason, result.reason
        settle(RESTART_DELAY * 3)
        assert reached(probe) == []
        assert state_of(probe, client) == State.PRIMARY_STATE_ACTIVE
        assert get_parameter(probe, DRIVER_NODE, "rx_depth").integer_value == depth


@pytest.mark.limit(60)
def test_setting_the_value_it_already_has_restarts_nothing(ros, boards):
    probe = Probe()
    probe.listen(f"{DRIVER_NODE}/transition_event", TransitionEvent)
    with running_node(ros, probe):
        settle(0.3)
        probe.rx.clear()
        current = get_parameter(probe, DRIVER_NODE, "rx_depth").integer_value
        assert set_parameter(probe, DRIVER_NODE, "rx_depth", current).successful
        settle(RESTART_DELAY * 3)
        assert reached(probe) == []
