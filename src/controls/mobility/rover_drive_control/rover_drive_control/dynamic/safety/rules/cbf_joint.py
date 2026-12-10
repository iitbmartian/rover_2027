"""The state the safety filter keeps per joint."""

from dataclasses import dataclass, field

OK, LIMITED, OVERLOAD, HOLD_HOT = "ok", "limited", "overload", "hold_hot"
STATES = (OK, LIMITED, OVERLOAD, HOLD_HOT)  # in the order of WheelGuard's constants


@dataclass
class CbfJoint:
    state: str = OK
    heat: float = 0.0
    current: float = 0.0  # A, the current that heats the model, signed like the model's
    w_hat: float = 0.0  # rad/s, observed speed (drive)
    d_hat: float = 0.0  # rad/s^2, observed load (drive)
    init: bool = False
    s: int = 0  # commanded direction, 0 when not asked to move
    lo: float = -1.0  # duty window given to the PID
    hi: float = 1.0
    u_r: float = None  # roll-away minimum push (signed), or None
    slack: float = 0.0  # A over the heat limit that roll-away needed
    binding: bool = False
    prog_f: float = 0.0  # rad/s, averaged progress along the command
    tgt: float = 0.0  # rad/s, |commanded speed|
    t_bad: float = 0.0
    t_conf: float = 0.0
    t_hot: float = 0.0
    i_meas_f: float = None  # A, low passed |measured|, None before a reading
    i_est: float = 0.0  # A, signed model current
    src: str = "model"  # "sensor" or "model": what heated the model last step
    k: float = 1.0  # measured / modelled
    t_mis: float = 0.0
    mismatch: bool = False
    u_t: float = None  # traction maximum push (signed), or None
    trac_bind: bool = False
    t_slipc: float = 0.0
    w_g_prev: float = None
    dw_g: float = 0.0
    slip_hold: bool = False
    events: list = field(default_factory=list)  # (t, joint, from, to, why)

    def go(self, t, joint, state, why):
        self.events.append((round(t, 3), joint, self.state, state, why))
        del self.events[:-20]
        self.state = state

    def note(self, t, joint, why):
        """An event without a state change."""
        self.events.append((round(t, 3), joint, self.state, self.state, why))
