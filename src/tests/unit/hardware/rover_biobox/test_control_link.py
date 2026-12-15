"""ControlPackets builds and cuts the control socket's [type, length, data] packets."""

import pytest
from rover_biobox.biobox_driver.control_link import ControlPackets
from rover_biobox.biobox_driver.frame_reader import OutOfStep
from rover_biobox.settings import BoardFile

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def values():
    return BoardFile.load().values


@pytest.fixture
def packets(values):
    return ControlPackets(values)


def by_layout(layout, **fields):
    """The packet laid out from the board file, field by field."""
    data = bytearray(layout["length"])
    for name, value in fields.items():
        data[layout[name]["offset"]] = value
    return bytes([layout["type"], layout["length"], *data])


@pytest.mark.parametrize("led, peltier", [(False, False), (True, False), (False, True), (1, 1)])
def test_a_relay_command_matches_the_board_file(packets, values, led, peltier):
    wanted = by_layout(values["relay_command"], led=int(led), peltier=int(peltier))
    assert packets.relay_command(led, peltier) == wanted


def test_the_relay_command_is_the_bytes_of_interface_md(packets):
    assert packets.relay_command(True, False) == bytes([1, 2, 1, 0])


def test_a_state_request_carries_its_token(packets, values):
    assert packets.state_request(7) == by_layout(values["state_request"], token=7)
    assert packets.state_request(7) == bytes([2, 1, 7])


def test_a_state_packet_is_read(packets):
    assert packets.feed(bytes([3, 3, 7, 1, 0])) == [(7, True, False)]


def test_a_state_split_over_reads_is_joined(packets):
    assert packets.feed(bytes([3])) == []
    assert packets.feed(bytes([3, 0, 0])) == []
    assert packets.feed(bytes([1])) == [(0, False, True)]


def test_two_states_in_one_read(packets):
    assert packets.feed(bytes([3, 3, 0, 1, 1, 3, 3, 9, 0, 0])) == [
        (0, True, True),
        (9, False, False),
    ]


def test_an_unknown_type_is_skipped(packets):
    assert packets.feed(bytes([42, 2, 5, 5, 3, 3, 1, 1, 0])) == [(1, True, False)]


def test_a_state_of_the_wrong_length_is_skipped(packets):
    assert packets.feed(bytes([3, 2, 1, 1, 3, 3, 2, 0, 1])) == [(2, False, True)]


def test_the_packet_sizes_are_those_of_interface_md(values):
    assert (values["packet_header_bytes"], values["packet_data_max"]) == (2, 8)


def test_the_data_limit_comes_from_the_board_file(values):
    smaller = ControlPackets({**values, "packet_data_max": 4})
    assert smaller.feed(bytes([42, 4, 0, 0, 0, 0])) == []
    with pytest.raises(OutOfStep, match="5"):
        smaller.feed(bytes([42, 5]))


def test_the_longest_packet_is_still_in_step(packets):
    assert packets.feed(bytes([42, 8, *range(8)])) == []


def test_a_length_above_8_is_out_of_step(packets):
    with pytest.raises(OutOfStep, match="9"):
        packets.feed(bytes([3, 9]))


def test_a_new_connection_starts_from_an_empty_buffer(packets):
    packets.feed(bytes([3, 3, 1]))
    packets.clear()
    assert packets.feed(bytes([3, 3, 4, 0, 0])) == [(4, False, False)]
