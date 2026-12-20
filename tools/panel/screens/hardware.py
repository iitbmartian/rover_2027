"""Hardware (F4): CAN buses, boards with start, stop, restart and the doctor, the battery, the
joints, the power box and the computers."""

from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical
from textual.widgets import Static

from ..widgets.box import Box
from ..widgets.graph import BatteryPlots
from ..widgets.hardware_boards import BoardTable
from ..widgets.hardware_words import (
    BusWords,
    ComputerWords,
    DoctorWords,
    HealthWords,
    JointWords,
    PowerWords,
)
from ..widgets.modals import Confirm
from .base import PanelScreen
from .overview import ASK as SET_ASK

ASK = {
    "start": "Start the {name} board?\n\nrover can start {name}",
    "stop": "Stop the {name} board?\n\nIt takes no commands until it is started again.",
    "restart": "Restart the {name} board?\n\nThe board is interrupted while it restarts.",
}
KEYS = {
    "g": "start_board",
    "k": "stop_board",
    "e": "restart_board",
    "d": "doctor",
    "h": "health",
    "f": "full_set",
    "b": "bench_set",
}
GRAPH_EVERY = 3  # updates between two redraws of the graphs: they cost the most
LOW = 33  # lines: below it the health and the doctor share one box
BOARD_KEYS = "G start  K stop  E restart  D doctor"


class HardwareScreen(PanelScreen):
    """CAN buses, boards and the doctor on the left, the battery, joints, power box and
    computers on the right. G start, K stop, E restart the selected board (each asked first), D
    runs the doctor, H shows the verdicts of rover_health: on a low terminal the two share a box.
    Capital and small letters do the same.

    Example:
        HardwareScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("g,G", "start_board", "Start board"),
        Binding("k,K", "stop_board", "Stop board"),
        Binding("e,E", "restart_board", "Restart board"),
        Binding("d,D", "doctor", "Doctor"),
        Binding("h,H", "health", "Health"),
        Binding("f,F", "full_set", "Full set", show=False),
        Binding("b,B", "bench_set", "Bench set", show=False),
    ]
    DEFAULT_CSS = """
    HardwareScreen { layout: horizontal; }
    #hw-left { width: 70; }
    #hw-right { width: 1fr; }
    #hw-buses-box { height: 6; }
    #hw-boards-box { height: 11; }
    #hw-health-box { height: 8; }
    #hw-doctor-box { height: 1fr; }
    HardwareScreen.-low #hw-health-box { height: 1fr; }
    HardwareScreen.-low #hw-doctor-box { display: none; }
    HardwareScreen.-low.-doctor #hw-health-box { display: none; }
    HardwareScreen.-low.-doctor #hw-doctor-box { display: block; }
    #hw-joints-box { height: 12; }
    HardwareScreen.-low #hw-joints-box { height: 3; }
    #hw-power-box { height: 3; }
    #hw-computers-box { height: 5; }
    #hw-doctor { height: 1fr; }
    HardwareScreen Static { text-wrap: nowrap; text-overflow: ellipsis; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self._shown = {}  # widget id -> what it shows now
        self._updates = 0

    def compose(self) -> ComposeResult:
        with Horizontal():
            with Vertical(id="hw-left"):
                with Box("CAN buses", id="hw-buses-box"):
                    yield Static(id="hw-buses")
                with Box("Boards", id="hw-boards-box"):
                    yield BoardTable(id="hw-boards")
                with Box("Health (H)", id="hw-health-box"):
                    yield Static(id="hw-health")
                with Box("Doctor (D)", id="hw-doctor-box"):
                    yield Static(id="hw-doctor")
            with Vertical(id="hw-right"):
                with Box("Battery", id="hw-battery-box"):
                    yield BatteryPlots(id="hw-battery")
                with Box("Joints", id="hw-joints-box"):
                    yield Static(id="hw-joints")
                with Box("Power box", id="hw-power-box"):
                    yield Static(id="hw-power")
                with Box("Computers (°C, load)", id="hw-computers-box"):
                    yield Static(id="hw-computers")

    def on_mount(self):
        self.query_one("#hw-boards-box", Box).border_subtitle = BOARD_KEYS

    def on_resize(self, event):
        self.set_class(event.size.height < LOW, "-low")

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        hardware = snap.hardware
        self._text("hw-buses", BusWords.lines(hardware.buses))
        self.query_one("#hw-boards", BoardTable).show(hardware.boards)
        room = max(1, self.query_one("#hw-doctor", Static).size.height)
        self._text("hw-doctor", DoctorWords.lines(hardware.doctor, room))
        self._text("hw-health", HealthWords.lines(hardware.health))
        self._text("hw-joints", JointWords.lines(hardware.joints))
        self._text("hw-power", PowerWords.lines(hardware.power_box))
        self._text("hw-computers", ComputerWords.lines(hardware.computers))
        graphs = self._updates % GRAPH_EVERY == 1
        self.query_one("#hw-battery", BatteryPlots).update_from(snap.battery, graphs)

    def _text(self, name, text):
        """Draw a Static again only when its words or colours changed."""
        seen = (text.plain, tuple(text.spans))
        if self._shown.get(name) != seen:
            self._shown[name] = seen
            self.query_one(f"#{name}", Static).update(text)

    @property
    def selected(self) -> str:
        return self.query_one("#hw-boards", BoardTable).selected

    # -- keys ----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """The keys of this screen while the focus is on the tab bar or elsewhere."""
        if self.app.screen is not self.screen:  # a question stands over the screen
            return False
        if self.has_focus_within:  # the bindings of this screen took the key already
            return False
        action = KEYS.get(event.key.lower())
        if action is None:
            return False
        getattr(self, f"action_{action}")()
        return True

    def action_start_board(self):
        self._ask("start")

    def action_stop_board(self):
        self._ask("stop")

    def action_restart_board(self):
        self._ask("restart")

    def _ask(self, verb):
        name = self.selected
        if not name:
            return

        def answer(yes):
            if yes:
                self.hub.board_action(verb, name)

        self.app.push_screen(Confirm(ASK[verb].format(name=name)), answer)

    def action_health(self):
        self.remove_class("-doctor")

    def action_doctor(self):
        self.add_class("-doctor")
        self.hub.can_doctor()

    def action_full_set(self):
        self._ask_set("full")

    def action_bench_set(self):
        self._ask_set("bench")

    def _ask_set(self, name):
        def answer(yes):
            if yes:
                self.hub.run_set(name)

        self.app.push_screen(Confirm(SET_ASK[name]), answer)
