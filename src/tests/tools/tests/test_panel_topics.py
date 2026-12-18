"""The Topics screen on Textual's test pilot with a FakeHub, and its plain classes on their own."""

import asyncio

import pytest

pytest.importorskip("textual")
pytest.importorskip("textual_plotext")

from textual.widgets import Static  # noqa: E402

from panel.app import PanelApp  # noqa: E402
from panel.data.hub import FakeHub  # noqa: E402
from panel.data.topics_data import TopicFilter, TopicRates, TopicView, TopicWords  # noqa: E402
from panel.screens.topics import TopicsScreen  # noqa: E402
from panel.widgets.box import Box  # noqa: E402
from panel.widgets.modals import Confirm  # noqa: E402
from panel.widgets.topics_table import TopicTable  # noqa: E402

pytest.importorskip("rich")
pytestmark = pytest.mark.unit


def run(check, size=(100, 30), first="f6"):
    hub = FakeHub()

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
def test_rates_count_arrivals_in_the_window_and_keep_a_history():
    rates = TopicRates()
    for at in (0.0, 0.5, 1.0, 1.5):
        rates.hear("/a", at)
    assert rates.rate("/a", 2.0) == 2.0  # 4 in 2 s
    assert rates.rate("/a", 10.0) == 0.0 and rates.rate("/none", 1.0) == 0.0
    rates.hear("/a", 11.0)
    rates.sample(11.5)
    assert rates.history("/a")[-1] == 0.5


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
        await pilot.press("enter")
        await pilot.pause(0.1)
        body = str(app.query_one("#t-body", Static).render())
        assert "twist:" in body and "linear:" in body and "x:" in body
        assert "Echo: /cmd_vel" in str(app.query_one("#t-echo", Box).border_title)
        await pilot.pause(1.0)
        asked = [c for c in hub.topics.calls if c[0] == "message"]
        assert 1 <= len(asked) <= 6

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
