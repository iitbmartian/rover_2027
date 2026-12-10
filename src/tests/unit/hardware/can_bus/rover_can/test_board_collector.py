"""BoardCollector: rates against the class file, heartbeat reply fields, last decoded values."""

import struct
from pathlib import Path

import pytest
from rover_can_supervisor.collectors.boards import (
    BoardCollector,
    BoardOptions,
    BoardPlan,
    BoardPlans,
)
from rover_configs import ConfigLoader
from rover_configs.wheel_boards.config_loader import ConfigLoader as WheelLoader
from rover_configs.wheel_boards.parameter_composer import config_hash

pytestmark = pytest.mark.unit

CONFIG = ConfigLoader(Path(__file__).resolve().parents[6] / "configs").load()
OPTIONS = BoardOptions(rate_window=2.0, rate_fraction=0.8, latency_warn=0.05, restart_window=30.0)
ROOT = Path(__file__).resolve().parents[6] / "configs"
HASH = config_hash(WheelLoader(ROOT).load(), "fr")


def sensors(drive_current=100, steer_current=0, velocity=2000, angle=5000):
    return struct.pack("<hhhh", drive_current, steer_current, velocity, angle)


def reply(state=0, protocol=1, hash_value=None, sequence=7, overflows=0):
    hash_value = HASH if hash_value is None else hash_value
    return struct.pack("<HBBHBB", 0, state, protocol, hash_value, sequence, overflows)


def collector(name="fr"):
    node = CONFIG.node(name)
    plan = BoardPlan(
        name, node.node_id, CONFIG.can_class(node.class_name), HASH if name == "fr" else None
    )
    return BoardCollector([plan], OPTIONS)


def feed(c, seconds, rate=50.0, **given):
    """Sensor frames at `rate` Hz for `seconds`, from t = 0."""
    for i in range(int(seconds * rate)):
        c.take("fr", "rx", 4, sensors(**given), i / rate)
    return seconds


def detail(c, now, state="healthy", delay=0.002):
    return c.detail("fr", state, delay, now)


def test_the_expected_rate_is_one_over_the_period_of_the_class():
    c = collector()
    now = feed(c, 3.0)
    level, text, values = detail(c, now)
    assert level == "ok"
    assert values["sensors.rate"] == "50.0 Hz of 50 Hz"


def test_a_rate_below_the_fraction_is_a_warning():
    c = collector()
    now = feed(c, 3.0, rate=20.0)
    level, text, _ = detail(c, now)
    assert level == "warn"
    assert text == "sensors 20 of 50 Hz"


def test_no_rate_is_judged_before_the_window_has_passed():
    c = collector()
    now = feed(c, 1.0, rate=20.0)
    assert detail(c, now)[0] == "ok"


def test_a_lost_board_is_not_judged_by_rate():
    c = collector()
    feed(c, 1.0, rate=20.0)
    assert detail(c, 10.0, state="lost")[0] == "ok"


def test_the_last_decoded_values_with_their_range():
    c = collector()
    c.take("fr", "rx", 4, sensors(velocity=-500, angle=1000), 0.0)
    c.take("fr", "rx", 4, sensors(velocity=2000, angle=15000), 0.02)
    c.take("fr", "rx", 4, sensors(velocity=1000, angle=5000), 0.04)
    values = detail(c, 0.05)[2]
    assert values["sensors.drive_velocity"] == "1 rad/s (min -0.5, max 2)"
    assert values["sensors.steer_angle"] == "0.5 rad (min 0.1, max 1.5)"
    assert values["sensors.drive_current"] == "1 A (min 1, max 1)"


def test_an_unknown_marker_is_not_a_value():
    c = collector()
    c.take("fr", "rx", 4, sensors(velocity=-32768), 0.0)
    assert "sensors.drive_velocity" not in detail(c, 0.01)[2]


def test_a_frame_of_another_length_is_ignored():
    c = collector()
    c.take("fr", "rx", 4, b"\x00\x01", 0.0)
    assert "sensors.drive_current" not in detail(c, 0.01)[2]


def test_the_heartbeat_reply_fields_are_shown():
    c = collector()
    c.take("fr", "rx", 6, reply(sequence=9, overflows=2), 1.0)
    values = detail(c, 1.1)[2]
    assert values["heartbeat_reply.last_sequence"] == "9"
    assert values["heartbeat_reply.overflows"] == "2"
    assert values["heartbeat_reply.config_hash"] == f"0x{HASH:04x} (the launch has the same)"


def test_a_config_hash_that_differs_from_the_launch_is_a_warning():
    c = collector()
    wrong = (HASH + 1) & 0xFFFF
    c.take("fr", "rx", 6, reply(hash_value=wrong), 1.0)
    level, text, values = detail(c, 1.1)
    assert level == "warn"
    assert (
        text == f"config_hash 0x{wrong:04x}, the launch has 0x{HASH:04x}: "
        "restart the node or reflash the board"
    )
    assert "differs" in values["heartbeat_reply.config_hash"]


def test_a_hash_the_launch_does_not_check_is_shown_without_a_warning():
    plans = BoardPlans.of(CONFIG, {"fr": -1}, boards=["fr"])
    assert plans[0].expected_hash is None
    c = BoardCollector(plans, OPTIONS)
    c.take("fr", "rx", 6, reply(hash_value=0), 1.0)
    level, text, values = detail(c, 1.1)
    assert (level, text) == ("ok", "")
    assert values["heartbeat_reply.config_hash"] == "0x0000"


def test_restarts_are_counted_from_the_restarted_bit_and_age_out():
    c = collector()
    c.take("fr", "rx", 6, reply(state=0), 1.0)
    c.take("fr", "rx", 6, reply(state=1), 2.0)  # restarted set
    c.take("fr", "rx", 6, reply(state=1), 2.1)  # still set: the same restart
    c.take("fr", "rx", 6, reply(state=0), 3.0)
    c.take("fr", "rx", 6, reply(state=1), 4.0)
    assert c.restarts_recent("fr", 5.0) == 2
    assert detail(c, 5.0)[2]["restarts"] == "2"
    assert c.restarts_recent("fr", 40.0) == 0


def test_the_heartbeat_latency_over_the_limit_is_a_warning():
    c = collector()
    c.take("fr", "rx", 4, sensors(), 0.9)
    level, text, values = detail(c, 1.0, delay=0.08)
    assert level == "warn"
    assert text == "heartbeat reply took 80 ms"
    assert values["heartbeat_latency_ms"] == "80.0"
    assert detail(c, 1.0, delay=-1.0)[2].get("heartbeat_latency_ms") is None


def test_the_sequence_lag_compares_the_sent_and_the_reported_sequence():
    c = collector()
    c.take("fr", "tx", 9, struct.pack("<hhB", 100, 0, 30), 1.0)
    c.take("fr", "rx", 6, reply(sequence=25), 1.0)
    assert detail(c, 1.1)[2]["sequence_lag"] == "5"
    c.take("fr", "tx", 9, struct.pack("<hhB", 100, 0, 3), 1.2)  # the counter wrapped
    assert detail(c, 1.3)[2]["sequence_lag"] == str((3 - 25) % 256)


def test_a_board_that_was_never_heard_shows_nothing_to_judge():
    c = collector()
    assert detail(c, 1.0) == ("ok", "", {})


def test_a_board_that_is_not_planned_is_ignored():
    c = collector()
    c.take("nobody", "rx", 4, sensors(), 0.0)
    assert c.detail("nobody", "healthy", 0.0, 1.0) == ("ok", "", {})
