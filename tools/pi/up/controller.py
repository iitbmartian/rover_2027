"""What the buttons of the Launch screen do, step by step. No ROS."""

import re
import time

from up.pi_link import LinkError

# parts in tools/config.yaml
HARDWARE, TELEOP, MOBILITY, HEALTH = "hardware", "teleop", "mobility", "health"
CAN_VERBS = ("start", "stop", "restart")
BOARD = re.compile(r"[a-z][a-z0-9_]{0,20}")


class Controller:
    """Keeps the full stack and the bench apart: only one of them ever commands the wheels.

    link: PiLink; joystick: Program; halt_bench(): stops what the bench sends;
    refresh(): called once new nodes run on the Pi.
    brake_answers(): True when the brake node is heard.

    Example:
        controller = Controller(link, joystick, halt, refresh, service, heard)
        jobs.start("full", controller.actions["full"])
    """

    def __init__(
        self, link, joystick, halt_bench, refresh, can_service, brake_answers, sleep=time.sleep
    ):
        self._link, self._joystick = link, joystick
        self._halt_bench, self._refresh = halt_bench, refresh
        self._can_service, self._brake_answers = can_service, brake_answers
        self._sleep = sleep
        self.actions = {
            "full": self.full,
            "full_wheels": lambda say: self.full(say, arm=False),
            "bench": lambda say: self.bench(say, loops=False),
            "bench_loops": lambda say: self.bench(say, loops=True),
            "stop": self.stop,
            "check": lambda say: self._expect(link.in_checkout("tools/rover can doctor", say)),
            "logs": lambda say: link.script(["log"], say),
            "record": lambda say: self._expect(link.script(["record"], say)),
            "unrecord": lambda say: self._expect(link.script(["unrecord"], say)),
        }

    @staticmethod
    def _expect(code):
        if code:
            raise LinkError(f"ended with exit code {code}")

    def _probe(self):
        state = self._link.probe()
        if not state.reachable:
            raise LinkError(f"the Pi does not answer: {state.problem}")
        return state

    def _bring_up_can(self, state, say):
        """can0 carries the wheels and must be up; a missing can1 is only said."""
        if any(v == "down" for v in state.can.values()) or state.can.get("can0") != "up":
            say(f"bringing up CAN ({', '.join(f'{k} {v}' for k, v in state.can.items())})")
            self._link.command(f"sudo -n systemctl restart {self._can_service}", say)
            self._sleep(1.0)
            state = self._probe()
        if state.can.get("can0") != "up":
            raise LinkError(f"can0 is {state.can.get('can0')}. Run once: rover up --setup")
        for bus, word in state.can.items():
            if word != "up":
                say(f"WARNING: {bus} is {word}, its boards will not answer")

    def _stop_pi(self, say):
        say("stopping what runs on the Pi")
        self._link.script(["stop"], say)
        left = [part for part, runs in self._probe().parts.items() if runs]
        if left:
            raise LinkError(f"still running on the Pi: {', '.join(left)}")

    def _start_pi(self, words, wanted, say, arm=True):
        """rover.sh start; LinkError when a wanted part does not run."""
        self._link.script(["start", *words], say, arm)
        state = self._probe()
        missing = [part for part in wanted if not state.parts.get(part)]
        if missing:
            raise LinkError(f"did not start: {', '.join(missing)} (press Logs)")

    def can(self, verb, board):
        """The action that starts, stops or restarts one board, or every bus without a board."""
        if verb not in CAN_VERBS or not (board is None or BOARD.fullmatch(str(board))):
            raise ValueError("start, stop or restart, and the name of a board")
        words = f"tools/rover can {verb}" + (f" {board}" if board else "")
        return lambda say: self._expect(self._link.in_checkout(words, say))

    def full(self, say, arm=True):
        """CAN, boards, the brake and mobility on the Pi, then the joystick here. Nothing engages
        the brake, but the joystick only starts once the brake could be used."""
        self._halt_bench()
        state = self._probe()
        if state.loops:
            self._joystick.stop()
            self._stop_pi(say)
            state = self._probe()
        self._bring_up_can(state, say)
        if state.drives:
            say("the stack already runs on the Pi, left as it is")
            if not state.parts.get(HEALTH):
                self._link.script(["start", "health"], say)  # it only reads: no brake, no motion
        else:
            self._start_pi(["full"], [HARDWARE, TELEOP, MOBILITY], say, arm)
        if self._probe().own_joystick:
            say("the stack on the Pi reads a gamepad plugged into the Pi, none is started here")
        else:
            if not self._brake_answers():
                raise LinkError("the stack runs, its brake does not answer: the joystick stays off")
            say("starting the joystick")
            try:
                self._joystick.start(settle=4.0)
            except RuntimeError as error:
                raise LinkError(f"the stack runs, the joystick does not: {error}") from None
        self._refresh()
        say("ready. The brake starts released: the sticks move the rover")

    def bench(self, say, loops):
        """The boards and the Bench node, with or without the wheel loops, and nothing else that
        moves a wheel."""
        self._halt_bench()
        self._joystick.stop()
        state = self._probe()
        if state.parts.get(MOBILITY) and not (loops and state.loops):
            self._stop_pi(say)
            state = self._probe()
        self._bring_up_can(state, say)
        wanted = [HARDWARE, TELEOP, MOBILITY] if loops else [HARDWARE]
        self._start_pi(["loops" if loops else "boards"], wanted, say)
        self._refresh()
        say("ready. Lift the wheels before the first run")

    def stop(self, say):
        self._halt_bench()
        self._joystick.stop()
        self._stop_pi(say)
