"""The relay keeper: what the LED and Peltier of the active box should be, and when to send it."""

import pytest
from rover_bio_control.box_supervisor.relay_keeper import RelayCommand, RelayKeeper

pytestmark = pytest.mark.unit

COMMAND_TIMEOUT = 10.0  # s, configs/bio/biobox.yaml
REPEAT = COMMAND_TIMEOUT / 4
MAX_ON = 60.0
CONFIRM = 1.0


def keeper(box=2):
    """A keeper on box, past the off command it sends to a new box."""
    made = RelayKeeper(REPEAT, MAX_ON, CONFIRM)
    made.set_box(box, 0.0)
    made.tick(0.0)
    return made


def sends(made, start, end, step=0.1):
    """(time, command) of each command sent between start and end."""
    out = []
    for i in range(round((end - start) / step) + 1):
        now = start + i * step
        command = made.tick(now)
        if command:
            out.append((round(now, 3), command))
    return out


def test_a_new_box_starts_with_both_outputs_off():
    made = RelayKeeper(REPEAT, MAX_ON, CONFIRM)
    made.set_box(3, 0.0)
    assert made.tick(0.0) == RelayCommand(3, False, False)
    assert made.tick(0.1) is None


def test_the_peltier_on_is_sent_at_once_and_repeated_every_quarter_timeout():
    made = keeper()
    assert made.request(2, False, True, 1.0) is None
    times = [t for t, _ in sends(made, 1.0, 9.0)]
    assert times == [1.0, 3.5, 6.0, 8.5]


def test_an_off_request_is_sent_at_once_and_stops_the_repeat():
    made = keeper()
    made.request(2, False, True, 1.0)
    made.tick(1.0)
    made.request(2, False, False, 2.0)
    assert sends(made, 2.0, 12.0) == [(2.0, RelayCommand(2, False, False))]


def test_the_peltier_goes_off_when_max_on_time_runs_out():
    made = keeper()
    made.request(2, True, True, 0.0)
    sent = sends(made, 0.0, MAX_ON + 5.0)
    assert sent[-1] == (MAX_ON, RelayCommand(2, True, False))
    assert not made.wanted.peltier and made.wanted.led


def test_the_led_alone_is_sent_once_and_never_repeated():
    made = keeper()
    made.request(2, True, False, 1.0)
    assert sends(made, 1.0, 30.0) == [(1.0, RelayCommand(2, True, False))]


def test_a_request_for_another_box_is_refused_and_says_why():
    made = keeper(box=2)
    why = made.request(1, True, True, 1.0)
    assert why == "request for box 1 ignored: the active box is 2"
    assert made.tick(1.0) is None
    assert not made.wanted.led


def test_the_board_state_confirms_the_wanted_state():
    made = keeper()
    made.request(2, True, False, 1.0)
    assert not made.confirmed
    made.on_state(2, True, False, 1.2)
    assert made.confirmed and made.unconfirmed_for(5.0) == 0.0


def test_a_command_without_a_matching_state_stays_unconfirmed_and_its_age_grows():
    made = keeper()
    made.on_state(2, False, False, 0.5)
    made.request(2, False, True, 1.0)
    made.on_state(2, False, False, 1.5)
    assert not made.confirmed
    assert made.unconfirmed_for(4.0) == pytest.approx(3.0)


def test_a_state_from_another_box_is_ignored():
    made = keeper(box=2)
    made.on_state(1, False, False, 0.5)
    assert not made.confirmed


def test_all_off_sends_off_even_when_off_is_already_wanted():
    made = keeper()
    made.all_off(1.0)
    assert made.tick(1.0) == RelayCommand(2, False, False)


def test_a_box_change_resets_the_wanted_state_to_off():
    made = keeper(box=2)
    made.request(2, True, True, 0.0)
    made.set_box(3, 0.0)
    assert (made.wanted.led, made.wanted.peltier) == (False, False)
    assert made.tick(0.5) == RelayCommand(3, False, False)


def test_no_box_sends_nothing():
    made = RelayKeeper(REPEAT, MAX_ON, CONFIRM)
    assert made.request(0, True, True, 0.0) is not None
    assert made.tick(0.0) is None


def test_a_new_box_counts_its_unconfirmed_time_from_the_box_change():
    made = RelayKeeper(REPEAT, MAX_ON, CONFIRM)
    made.set_box(3, 100.0)
    assert made.unconfirmed_for(100.1) == pytest.approx(0.1)


def test_a_silent_board_unconfirms_within_confirm_timeout_of_a_repeat():
    made = keeper()
    made.request(2, False, True, 1.0)
    made.tick(1.0)
    made.on_state(2, False, True, 1.1)
    assert made.confirmed
    assert made.tick(3.5) is not None  # a repeat, and the board stays silent
    made.tick(4.4)
    assert made.confirmed
    made.tick(4.5)
    assert not made.confirmed
    assert made.unconfirmed_for(5.0) == pytest.approx(1.5)


def test_a_reply_after_the_repeat_confirms_again():
    made = keeper()
    made.request(2, False, True, 1.0)
    made.tick(1.0)
    made.tick(3.5)
    made.tick(4.5)
    made.on_state(2, False, True, 4.6)
    assert made.confirmed
