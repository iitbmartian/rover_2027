"""The roll-away rule: a drive asked to move may not run backwards faster than w_back.

Barrier B = s w + w_back, s the commanded direction. With the speed model w' = b0 u - a w + d
(d the load, from the observer) the duty must keep
    s (b0 u - a w_hat + d_hat) >= -alpha_r (s w_hat + w_back),
a minimum push in the commanded direction. In a normal reversal the PID already decelerates harder
than this asks. It is hard: when the heat window is in the way, the window gives way (slack), and
that is reported as a conflict.
"""

import math


class RollawayRule:
    @staticmethod
    def need(s, g):
        """The signed minimum push u_r (u * s >= u_r * s), or None when the rule is off."""
        if not s.rollaway or g.s == 0:
            return None
        need = (-s.alpha_r * (g.s * g.w_hat + s.w_back) - g.s * (g.d_hat - s.a * g.w_hat)) / s.b0
        return g.s * need

    @staticmethod
    def enforce(s, g, motor, heat_limit, u):
        """-> (duty, conflict, over): over means roll-away beats traction."""
        d, conflict, over = g.s, False, False
        if g.u_t is not None and g.u_r * d > g.u_t * d + 1e-9 and u * d < g.u_r * d:
            over = True
        if u * d < g.u_r * d:  # the PID pushes less than roll-away needs
            edge = g.hi if d > 0 else g.lo
            if g.u_r * d > edge * d + 1e-9:  # beyond the heat window: it gives way
                conflict = True
                g.slack = abs(motor.current(g.u_r, g.w_hat)) - heat_limit
            u = g.u_r
        if abs(u) > 1.0:  # beyond the actuator: cannot be met
            conflict = True
            u = math.copysign(1.0, u)
        return u, conflict, over
