"""Parameter changes that a node takes while it runs: kinds, checks, the restart burst and the wait
for a zero command. Holds no ROS type, so the tables and the restart order are tested alone."""

import math

LIVE = "live"  # applied at once, while the node keeps running
RESTART = "restart"  # the node rebuilds its parts once, restart_delay after the first change
START = "start"  # used while the node starts: a change is refused, the program has to start again

# the two refusals that are no mistake in the value; a tool that sends values tells them apart
NOT_OURS = "is not a parameter of this node"
START_ONLY = "is read at start only, restart the node"

# set by ROS itself, not a value of the node
FRAMEWORK = ("use_sim_time",)


class Checks:
    """One check per parameter: check(value) is the reason a value is refused, empty when it is
    fine. Holds no state.

    Example:
        >>> Checks.number("max_duty", above=0.0, at_most=1.0)(float("nan"))
        'max_duty: nan is not a finite number'
        >>> Checks.number("max_duty", above=0.0, at_most=1.0)(1.5)
        'max_duty: 1.5 is above the largest value 1.0'
    """

    @staticmethod
    def is_number(value):
        """True for an int or a float, not for a bool."""
        return isinstance(value, int | float) and not isinstance(value, bool)

    @staticmethod
    def number(name, above=None, at_least=None, at_most=None, below=None):
        """A finite number in the range given. above and below leave the bound out, at_least and
        at_most keep it."""

        def check(value):
            if not Checks.is_number(value):
                return f"{name}: {value!r} is not a number"
            if not math.isfinite(value):
                return f"{name}: {value} is not a finite number"
            if above is not None and not value > above:
                return f"{name}: {value} is not above {above}"
            if at_least is not None and value < at_least:
                return f"{name}: {value} is below the smallest value {at_least}"
            if at_most is not None and value > at_most:
                return f"{name}: {value} is above the largest value {at_most}"
            if below is not None and not value < below:
                return f"{name}: {value} is not below {below}"
            return ""

        return check

    @staticmethod
    def whole(name, low, high):
        """A whole number from low to high."""

        def check(value):
            if isinstance(value, bool) or not isinstance(value, int):
                return f"{name}: {value!r} is not a whole number"
            if not low <= value <= high:
                return f"{name}: {value} is not in {low} to {high}"
            return ""

        return check

    @staticmethod
    def flag(name):
        """True or false."""

        def check(value):
            return "" if isinstance(value, bool) else f"{name}: {value!r} is not true or false"

        return check

    @staticmethod
    def one_of(name, allowed):
        """One of the listed values."""

        def check(value):
            if isinstance(value, bool) or value not in allowed:
                return f"{name}: {value!r} is not one of {list(allowed)}"
            return ""

        return check

    @staticmethod
    def at_start(name):
        """The (kind, check) of a value that the node uses while it starts: a change is refused."""
        return START, lambda value: f"{name}: {START_ONLY}"

    @staticmethod
    def sign(name):
        """1 or -1, as a number."""

        def check(value):
            if not Checks.is_number(value) or abs(value) != 1:
                return f"{name}: {value!r} is not 1 or -1"
            return ""

        return check

    @staticmethod
    def topic(name, needs=""):
        """A topic name: letters, digits, _, ~ and /, no empty part, not starting with a digit.
        needs: text the name has to hold, such as the {w} of a wheel."""

        def check(value):
            if not isinstance(value, str):
                return f"{name}: {value!r} is not text"
            text = value.replace(needs, "x") if needs else value
            parts = text.split("/")
            allowed = all(c.isalnum() or c in "_/~" for c in text)
            if not text or not allowed or "" in parts[1:] or text[0].isdigit():
                return f"{name}: {value!r} is not a topic name"
            if needs and needs not in value:
                return f"{name}: {value!r} does not hold {needs}"
            return ""

        return check


class ParameterTable:
    """The kind and the check of every parameter of a node, and the check of a change as a whole.

    rows is {name: (kind, check)}. whole(values) is the reason a set of values together is wrong,
    empty when it is fine; it sees every value of the table with the change applied, so a pair such
    as a start effort below a stop effort is refused whichever of the two changed.

    Example:
        >>> table = ParameterTable({"rate": (LIVE, Checks.number("rate", above=0.0))})
        >>> table.refusal({"rate": -1.0}, {"rate": 5.0})
        'rate: -1.0 is not above 0.0'
        >>> table.refusal({"speed": 1.0}, {"rate": 5.0})
        'speed: is not a parameter of this node'
    """

    def __init__(self, rows, whole=None):
        self.rows = dict(rows)
        self._whole = whole

    def refusal(self, changed, current):
        """Why a change, taken whole, is refused; empty when every value passes. current holds the
        values now. Nothing is set by this."""
        for name, value in changed.items():
            if name in FRAMEWORK:
                continue
            if name not in self.rows:
                return f"{name}: {NOT_OURS}"
            why = self.rows[name][1](value)
            if why:
                return why
        values = {**current, **{n: v for n, v in changed.items() if n in self.rows}}
        return self._whole(values) if self._whole else ""

    def split(self, changed, known):
        """(the live values that differ from known, True when a restart value differs)."""
        live, restart = {}, False
        for name, value in changed.items():
            if name not in self.rows or (name in known and known[name] == value):
                continue
            if self.rows[name][0] == LIVE:
                live[name] = value
            else:
                restart = True
        return live, restart


class RestartBurst:
    """One restart for a burst of changes: the first change starts a timer of `delay` seconds, the
    changes inside that window share it, and the timer fires restart once.

    port starts and resets a timer: port.start(delay, callback) gives a handle, port.reset(handle,
    delay) arms it again, port.cancel(handle) ends it.

    Example:
        burst = RestartBurst(0.5, port, restart)
        burst.request()   # starts the timer
        burst.request()   # inside the window: the same restart
    """

    def __init__(self, delay, port, restart):
        self.delay = delay
        self._port, self._restart = port, restart
        self._timer = None
        self.armed = False

    def request(self):
        """A restart value changed."""
        if self.armed:
            return
        self.armed = True
        if self._timer is None:
            self._timer = self._port.start(self.delay, self._fire)
        else:
            self._port.reset(self._timer, self.delay)

    def _fire(self):
        if not self.armed:
            return
        self._port.cancel(self._timer)
        self.armed = False
        self._restart()


class ZeroWait:
    """Holds motion back after a restart until a zero command comes.

    Example:
        >>> wait = ZeroWait()
        >>> wait.begin()
        >>> wait.passes(is_zero=False), wait.passes(is_zero=True), wait.passes(is_zero=False)
        (False, True, True)
    """

    def __init__(self):
        self.waiting = False

    def begin(self):
        """Wait for a zero command from now on."""
        self.waiting = True

    def passes(self, is_zero):
        """True when a command may go on. A zero command ends the wait and goes on itself."""
        if self.waiting and is_zero:
            self.waiting = False
        return not self.waiting


class RestartRun:
    """The order of one restart: stop first, wait for a zero, then rebuild.

    stop() sends every commanded board its stop on the topics in use. rebuild() makes the new parts
    from the new values and swaps them in only when all are made; it raises when it cannot. The wait
    for a zero begins before the rebuild, so a rebuild that fails leaves the old parts running and
    the wait in force.

    Example:
        run = RestartRun(stop, rebuild, wait)
        error = run.run()   # empty: rebuilt; else why the old parts keep running
    """

    def __init__(self, stop, rebuild, wait):
        self._stop, self._rebuild, self.wait = stop, rebuild, wait
        self.count = 0

    def run(self):
        """One restart. Returns the reason the rebuild failed, empty when it worked."""
        self._stop()
        self.wait.begin()
        self.count += 1
        try:
            self._rebuild()
        except (ValueError, KeyError, TypeError, RuntimeError, OSError) as error:
            return str(error) or type(error).__name__
        return ""
