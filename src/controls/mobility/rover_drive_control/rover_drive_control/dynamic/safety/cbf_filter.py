"""Safety filter from control barrier functions: keeps each motor within its heat budget and
a drive asked to move from rolling back, with the duty closest to what the PID asks.

Each rule is a barrier B >= 0 that may shrink no faster than alpha B. With one duty per joint and
rules affine in it, the filter is a clamp: the heat and traction rules become the duty window the
PID clamps to (its anti windup sees it), and the hard roll-away rule is applied after the PID
(post). Rules: motor_heat.HeatBarrier, rules/traction_rule.py, rules/rollaway_rule.py; reports:
rules/progress_report.py.
"""

import math
from dataclasses import replace

from rover_drive_control.dynamic.safety.motor_heat import HeatBarrier
from rover_drive_control.dynamic.safety.rules.cbf_joint import (
    HOLD_HOT,
    LIMITED,
    OK,
    OVERLOAD,
    CbfJoint,
)
from rover_drive_control.dynamic.safety.rules.current_sensing import CurrentSensing
from rover_drive_control.dynamic.safety.rules.progress_report import ProgressReport
from rover_drive_control.dynamic.safety.rules.rollaway_rule import RollawayRule
from rover_drive_control.dynamic.safety.rules.traction_rule import TractionRule


class CbfFilter:
    """Example:
    guard = CbfFilter({"fl_drive": motor, ...}, {"fl_drive": drive_settings, ...})
    windows = guard.update(dt, last_duty, speeds, wants_move, direction, targets)
    u = guard.post("fl_drive", pid_output)
    """

    def __init__(self, motors, settings):
        """motors {joint: MotorElectrics}, settings {joint: CbfSettings}."""
        self.motors = dict(motors)
        self.settings = dict(settings)
        self.j = {n: CbfJoint() for n in self.motors}
        self.t, self.dt = 0.0, 0.01
        self.meas = {}  # joint -> (A, time of reading)
        self.ground = {}  # drive joint -> (rad/s, time)

    def set_measured(self, currents):
        """Current sensor readings {joint: A}, at this filter's present time."""
        for j, a in currents.items():
            if a is not None and math.isfinite(a):
                self.meas[j] = (float(a), self.t)

    def set_ground(self, rates):
        """Ground speed under each drive wheel along its rolling direction {joint: rad/s}."""
        for j, w in rates.items():
            if w is not None and math.isfinite(w):
                self.ground[j] = (float(w), self.t)

    def update(self, dt, u_last, speeds, wants_move, direction, targets):
        """-> {joint: (low, high)} duty windows for the PIDs."""
        self.t += dt
        self.dt = dt
        out = {}
        for name, m in self.motors.items():
            w = speeds.get(name)
            if w is None or not math.isfinite(w):
                continue
            s, g, drive = self.settings[name], self.j[name], name.endswith("_drive")
            u = u_last.get(name, 0.0)
            if drive:
                self._observe(s, g, w, u, dt)
            ws = g.w_hat if drive else w
            g.i_est = m.current(u, ws)
            i_heat = CurrentSensing.heating(self.t, name, s, g, self.meas.get(name), dt)
            g.current = math.copysign(i_heat, g.i_est) if g.i_est else i_heat
            g.heat = HeatBarrier.heat(s, g.heat, i_heat, dt)
            move = bool(wants_move.get(name, False))
            g.s = direction.get(name, 0) if move else 0
            g.tgt = targets.get(name, 0.0)
            self._moving(name, g, move)
            if not move:
                g.lo, g.hi, g.u_r = -1.0, 1.0, None
            else:
                g.lo, g.hi = m.duty_window(HeatBarrier.limit(s, g.heat) / g.k, ws)
                g.u_r = RollawayRule.need(s, g) if drive else None
                ground = self.ground.get(name) if drive else None
                TractionRule.apply(s, g, ground, self.t, dt)
            if not (drive and move):
                g.u_t, g.trac_bind = None, False
            if drive and not move:
                ProgressReport.hold_check(self.t, name, s, g, dt)
            g.prog_f += dt / (s.t_progress + dt) * ((w * g.s if g.s else 0.0) - g.prog_f)
            out[name] = (g.lo, g.hi)
        return out

    def post(self, name, u):
        """After the PID: the hard roll-away rule, letting the heat window give way. -> duty."""
        g = self.j.get(name)
        if g is None:
            return u
        s = self.settings[name]
        conflict = False
        g.slack = 0.0
        g.trac_bind = g.u_t is not None and g.s != 0 and u * g.s >= g.u_t * g.s - s.bind_tol
        gr = self.ground.get(name)
        fresh = gr is not None and self.t - gr[1] <= s.ground_timeout
        over = g.s != 0 and fresh and g.s * gr[0] < -s.w_back  # sliding back under the wheel
        if g.u_r is not None:
            limit = HeatBarrier.limit(s, g.heat)
            u, conflict, beaten = RollawayRule.enforce(s, g, self.motors[name], limit, u)
            over = over or beaten
        g.binding = g.s != 0 and (
            conflict
            or abs(u) >= 1.0 - s.bind_tol
            or (u >= g.hi - s.bind_tol and g.hi < 1.0 and g.s > 0)
            or (u <= g.lo + s.bind_tol and g.lo > -1.0 and g.s < 0)
        )
        ProgressReport.slipping_hold(self.t, name, s, g, over, self.dt)
        ProgressReport.report(self.t, name, s, g, conflict, self.dt)
        return u

    def _observe(self, s, g, w, u, dt):
        """Speed and load observer on the model w' = b0 u - a w + d."""
        if not g.init:
            g.w_hat, g.init = w, True
        e = w - g.w_hat
        g.w_hat += dt * (s.b0 * u - s.a * g.w_hat + g.d_hat + 2 * s.wo * e)
        g.d_hat += dt * (s.wo**2 * e)

    def _moving(self, name, g, move):
        if not move and g.state in (LIMITED, OVERLOAD):
            self.clear(name, "command stopped")
        if move and g.state == HOLD_HOT:
            g.t_hot = 0.0
            g.go(self.t, name, OK, "moving again")

    def hot_holds(self):
        """Parked drives whose hold is overheating: the park supervisor's cue."""
        return sorted(n for n, g in self.j.items() if g.state == HOLD_HOT)

    def overloaded(self):
        """Joints reporting "cannot progress": the planner's cue."""
        return sorted(n for n, g in self.j.items() if g.state in (LIMITED, OVERLOAD))

    def clear(self, joint, why):
        g = self.j[joint]
        g.t_bad = g.t_conf = g.t_hot = 0.0
        if g.state != OK:
            g.go(self.t, joint, OK, why)

    def reset(self):
        """Fresh state; the heat stays, a motor does not cool on a restart."""
        for name, g in self.j.items():
            self.j[name] = replace(CbfJoint(), heat=g.heat)

    def pop_events(self):
        ev = sorted(e for g in self.j.values() for e in g.events)
        for g in self.j.values():
            g.events = []
        return ev
