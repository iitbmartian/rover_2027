"""The Topics screen on Textual's test pilot with a FakeHub, and its plain classes on their own."""

import asyncio
import sys
import time

import pytest
from textual.widgets import Static

from panel.app import PanelApp
from panel.data.hub import FakeHub
from panel.data.topics_data import SEARCH, TopicFilter, TopicRate, TopicView, TopicWords
from panel.screens.topics import ECHO_EVERY, TopicsScreen
from panel.widgets.box import Box
from panel.widgets.modals import Confirm
from panel.widgets.topics_table import TopicCells, TopicTable

pytestmark = pytest.mark.unit


def run(check, size=(100, 30), first="f6", sample=None):
    hub = FakeHub()
    if sample:
        hub.topics.SAMPLE = sample

    async def go():
        app = PanelApp(hub)
        async with app.run_test(size=size) as pilot:
            await pilot.pause(0.2)
            if first:
                await pilot.press(first)
                await pilot.pause(0.5)
            await check(app, pilot, hub)

    asyncio.run(go())
    return hub


def watching(hub):
    return [c[1] for c in hub.calls if c[0] == "topics_watch"]


# -- plain classes -----------------------------------------------------------------------------
def test_the_filter_matches_every_word_of_a_name_or_a_type():
    topics = [
        TopicView("/cmd_vel", "geometry_msgs/msg/TwistStamped"),
        TopicView("/battery", "x/msg/B"),
    ]
    assert [t.name for t in TopicFilter.apply(topics, "TWIST cmd")] == ["/cmd_vel"]
    assert len(TopicFilter.apply(topics, "")) == 2


def test_a_message_prints_as_yaml_like_text():
    text = TopicWords.yaml({"a": 1.5, "b": {"c": True, "d": [1, 2]}, "e": ""})
    assert text.splitlines() == ["a: 1.5", "b:", "  c: true", "  d: [1, 2]", "e: ''"]
    assert TopicWords.hz(0) == "0" and TopicWords.hz(2.25) == "2.2" and TopicWords.hz(19.6) == "20"


# -- the screen --------------------------------------------------------------------------------
def test_the_list_shows_every_topic_with_type_and_rate():
    async def check(app, pilot, hub):
        table = app.query_one(TopicTable)
        assert "/cmd_vel" in table.names and len(table.names) == len(hub.topics.SAMPLE)
        assert "of 7" in str(app.query_one("#t-list", Box).border_title)

    run(check)


def test_the_filter_narrows_the_list_and_escape_clears_it():
    async def check(app, pilot, hub):
        await pilot.press("slash")
        await pilot.press("c", "a", "n", "X")  # a capital types a letter, it is no panel key
        await pilot.pause(0.3)
        assert all("can" in n for n in app.query_one(TopicTable).names)
        assert not [c for c in hub.calls if c[0] == "brake"]
        await pilot.press("escape")
        await pilot.pause(0.3)
        assert len(app.query_one(TopicTable).names) == 7
        await pilot.press("ctrl+x")  # still stop all
        await pilot.pause(0.2)
        assert isinstance(app.screen, Confirm)

    run(check)


def test_enter_echoes_the_selected_topic_at_most_five_times_a_second():
    async def check(app, pilot, hub):
        table = app.query_one(TopicTable)
        table.focus()
        table.move_cursor(row=table.names.index("/cmd_vel"))
        await pilot.pause(0.1)
        hub.topics.calls.clear()
        began = time.monotonic()
        await pilot.press("enter")
        await pilot.pause(0.1)
        body = str(app.query_one("#t-body", Static).render())
        assert "twist:" in body and "linear:" in body and "x:" in body
        assert "Echo: /cmd_vel" in str(app.query_one("#t-echo", Box).border_title)
        await pilot.pause(1.0)
        asked = [c for c in hub.topics.calls if c[0] == "message"]
        most = (time.monotonic() - began) / ECHO_EVERY + 1  # waits can take longer
        assert 1 <= len(asked) <= most

    run(check)


def test_the_hub_subscribes_only_while_the_screen_shows():
    async def check(app, pilot, hub):
        assert hub.topics.subscribed > 0 and watching(hub) == [True]
        await pilot.press("f1")
        await pilot.pause(0.3)
        assert hub.topics.subscribed == 0 and watching(hub) == [True, False]
        await pilot.pause(0.3)
        assert watching(hub) == [True, False]  # nothing is asked while another screen shows
        await pilot.press("f6")
        await pilot.pause(0.3)
        assert hub.topics.subscribed > 0 and watching(hub) == [True, False, True]
        await pilot.press("q")
        await pilot.pause(0.3)
        assert hub.topics.subscribed == 0

    hub = run(check)
    assert watching(hub)[-1] is False


def test_the_title_says_the_list_is_still_searching():
    async def check(app, pilot, hub):
        box = app.query_one("#t-list", Box)
        assert "searching" in str(box.border_title)
        hub.topics.searching = False
        await pilot.pause(0.5)
        assert "searching" not in str(box.border_title)

    run(check)


def test_the_screen_never_subscribes_when_it_was_never_opened():
    async def check(app, pilot, hub):
        await pilot.press("f2")
        await pilot.pause(0.3)
        assert watching(hub) == [] and hub.topics.subscribed == 0

    run(check, first="")


@pytest.mark.parametrize("size", [(100, 30), (140, 40)])
def test_the_screen_fits_with_no_scrollbar_of_its_own(size):
    async def check(app, pilot, hub):
        screen = app.query_one(TopicsScreen)
        for box in [screen, *app.query(Box)]:
            assert box.max_scroll_y == 0 and box.max_scroll_x == 0
        assert screen.region.bottom <= app.size.height

    run(check, size)


MANY = tuple((f"/many/topic_{i:02d}", "std_msgs/msg/Float64", 5.0 + i) for i in range(60))


def test_the_list_keeps_its_scroll_and_cursor_while_the_rates_change():
    async def check(app, pilot, hub):
        table = app.query_one(TopicTable)
        table.focus()
        table.move_cursor(row=25)
        await pilot.pause(0.2)
        table.scroll_to(y=12, animate=False)
        await pilot.pause(0.2)
        assert table.scroll_y == 12
        await pilot.pause(1.0)  # ten refreshes, every rate and sparkline changes
        assert table.scroll_y == 12 and table.cursor_name == "/many/topic_25"
        newest = {t.name: t for t in app.query_one(TopicsScreen)._topics}
        drawn = [c.plain for c in table.get_row("/many/topic_25")]
        assert drawn == [c.plain for c in TopicCells.row(newest["/many/topic_25"])]

    run(check, sample=MANY)


def test_a_new_topic_keeps_the_cursor_on_its_topic():
    async def check(app, pilot, hub):
        table = app.query_one(TopicTable)
        table.move_cursor(row=30)
        await pilot.pause(0.2)
        hub.topics.SAMPLE = (("/many/aaa", "std_msgs/msg/Bool", 1.0), *MANY)
        await pilot.pause(0.3)
        assert table.names[0] == "/many/aaa" and table.cursor_name == "/many/topic_30"

    run(check, sample=MANY)


def test_moving_the_mouse_keeps_the_topics_counted():
    async def check(app, pilot, hub):
        for place in ("#t-table", "#t-echo", "#t-filter", "#tabs", "#t-table"):
            await pilot.hover(place)
            await pilot.pause(0.1)
        assert watching(hub) == [True] and hub.topics.subscribed > 0

    run(check)


class ProbeNode:
    """What TopicProbe uses of rclpy's Node, and only that."""

    def __init__(self):
        self.heard = {}
        self.kinds = {
            "/brake": "std_msgs/msg/Bool",
            "/image": "sensor_msgs/msg/Image",
            "/odd": "no_such_package/msg/Thing",
        }

    def get_topic_names_and_types(self):
        return [(name, [kind]) for name, kind in self.kinds.items()]

    def create_subscription(self, kind, name, heard, qos, *, raw):
        assert raw
        self.heard[name] = heard
        return name

    def destroy_subscription(self, name):
        del self.heard[name]


def probe_at(said):
    pytest.importorskip("rclpy")
    from panel.data.topics_probe import TopicProbe

    now = [0.0]
    node = ProbeNode()
    return TopicProbe(node, said.append, lambda: now[0]), node, now


def test_the_probe_counts_and_leaves_images_until_they_are_echoed():
    said = []
    probe, node, now = probe_at(said)
    probe.look()
    assert list(node.heard) == ["/brake"]
    for _ in range(200):
        node.heard["/brake"](b"")
    now[0] = 1.0
    probe.look()
    topics = said[-1]["topics"]
    assert topics["/brake"] == ["std_msgs/msg/Bool", 200.0]
    assert topics["/image"][1] is None and topics["/odd"][1] is None
    now[0] = 2.0
    probe.look()
    now[0] = 3.5
    probe.look()
    assert said[-1]["topics"]["/brake"][1] == 0.0  # the burst is older than the window
    probe.wanted = "/image"
    probe.look()
    assert set(node.heard) == {"/brake", "/image"}
    probe.wanted = ""
    probe.look()
    assert set(node.heard) == {"/brake"}


def test_the_probe_keeps_a_topic_that_left_the_graph_and_its_count():
    said = []
    probe, node, now = probe_at(said)
    probe.look()
    del node.kinds["/brake"]  # discovery missed it for a moment
    node.heard["/brake"](b"")
    node.heard["/brake"](b"")
    now[0] = 1.0
    probe.look()
    assert said[-1]["topics"]["/brake"] == ["std_msgs/msg/Bool", 2.0]
    assert "/brake" in node.heard
    node.kinds["/new"] = "std_msgs/msg/Bool"
    probe.look()
    assert {"/brake", "/new"} <= set(said[-1]["topics"])


def rates(messages, until, look=0.5):
    """The rates a TopicRate reads twice a second, for message times in `messages`."""
    meter, count, out, now = TopicRate(0.0), 0, [], 0.0
    while now <= until:
        count += sum(1 for t in messages if now - look < t <= now)
        out.append(meter.read(now, count))
        now += look
    return out


def test_a_slow_topic_reads_its_rate_on_every_look():
    seen = rates([2.0 * k for k in range(1, 30)], until=40.0)
    assert all(0.4 <= hz <= 0.6 for hz in seen[24:])
    seen = rates([5.0 * k for k in range(1, 10)], until=40.0)
    assert all(0.15 <= hz <= 0.3 for hz in seen[30:])


def test_a_slow_topic_that_stops_reads_zero():
    seen = rates([2.0 * k for k in range(1, 10)], until=30.0)
    assert seen[-1] == 0.0


def test_a_new_count_has_no_reading_before_one_second_of_messages():
    meter = TopicRate(0.0)
    assert meter.read(0.0, 0) is None  # the probe reads it in the look that subscribes
    assert meter.read(0.5, 0) is None
    assert meter.read(1.0, 10) is None  # heard since 0.5 s: half a second counted
    assert meter.read(1.5, 20) == 20.0


def test_a_topic_never_heard_reads_zero_after_one_window():
    seen = rates([], until=3.0)
    assert seen[:4] == [None] * 4 and seen[4:] == [0.0, 0.0, 0.0]


def test_the_probe_says_a_topic_with_no_reading_yet_without_a_rate():
    said = []
    probe, node, now = probe_at(said)
    probe.look()
    assert said[-1]["topics"]["/brake"] == ["std_msgs/msg/Bool"]
    assert said[-1]["topics"]["/image"] == ["sensor_msgs/msg/Image", None]


def test_the_probe_says_the_newest_message_once():
    said = []
    probe, node, _ = probe_at(said)
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Bool

    probe.wanted = "/brake"
    probe.look()
    node.heard["/brake"](serialize_message(Bool(data=True)))
    said.clear()
    probe.echo()
    probe.echo()
    assert said == [{"echo": "/brake", "text": "data: true"}]


STAND_IN = """
import json, sys
print(json.dumps({"topics": {"/a": ["x/msg/A", 12.5], "/image": ["x/msg/I", None]}}), flush=True)
print(json.dumps({"topics": {"/image": ["x/msg/I", None]}}), flush=True)
for line in sys.stdin:
    print(json.dumps({"echo": line.strip(), "text": "data: 1"}), flush=True)
"""


def test_real_topics_run_the_probe_only_while_watched():
    from panel.data.topics_ros import RosTopics

    def wait(true):
        end = time.monotonic() + 10
        while not true() and time.monotonic() < end:
            time.sleep(0.01)
        assert true()

    topics = RosTopics([sys.executable, "-c", STAND_IN])
    assert topics.list() == () and not topics.running
    topics.watch(True)
    process = topics._process
    wait(lambda: len(topics.list()) == 2)
    assert topics.list()[0] == TopicView("/a", "x/msg/A", 12.5, (12.5,))
    assert topics.list()[1].hz is None and TopicWords.hz(None) == "—"
    topics.message("/a")
    wait(lambda: topics.message("/a") == "data: 1")
    topics.watch(False)
    assert not topics.running
    wait(lambda: process.poll() is not None)  # it ends without the screen waiting
    topics.watch(True)
    assert [t.name for t in topics.list()] == ["/a", "/image"]  # kept while the probe starts
    topics.watch(False)


def test_real_topics_keep_the_last_rate_until_the_probe_has_a_new_one():
    from panel.data.topics_ros import RosTopics

    topics = RosTopics([sys.executable, "-c", ""])
    topics._take({"topics": {"/a": ["x/msg/A", 12.5], "/image": ["x/msg/I", 3.0]}})
    topics._forget()  # the screen was left and opened again
    assert [t.hz for t in topics.list()] == [12.5, 3.0]
    topics._take({"topics": {"/a": ["x/msg/A"], "/image": ["x/msg/I", None]}})
    assert [t.hz for t in topics.list()] == [12.5, None]  # an image the echo left: not counted


def test_real_topics_search_for_a_while_after_the_screen_opens():
    from panel.data.topics_ros import RosTopics

    now = [0.0]
    topics = RosTopics([sys.executable, "-c", STAND_IN], clock=lambda: now[0])
    assert not topics.searching
    topics.watch(True)
    assert topics.searching
    now[0] = SEARCH + 0.1
    assert not topics.searching
    topics.watch(False)
