"""The traction rule: the most a drive wheel may push before it slips.

Slip speed along the command sigma = s (w_hat - w_g), w_g the ground's speed under the wheel. The
barrier B = sigma_max - sigma with sigma_max = max(lambda_max |w_g|, dw_min) (a slip ratio at
speed, a speed margin near standstill). With the speed model w' = b0 u - a w + d:
    s u <= (alpha_t B + s dw_g/dt + s (a w_hat - d_hat)) / b0,  never below 0.
Far from the limit it is far above what the PID asks; past it the push is cut, never reversed.
It narrows the duty window, so the PID's anti windup holds its integral.
"""


class TractionRule:
    @staticmethod
    def apply(s, g, ground, t, dt):
        """Sets g.u_t and narrows g.lo or g.hi. ground: (rad/s, time) or None."""
        g.u_t = None
        if not s.traction or g.s == 0 or ground is None or t - ground[1] > s.ground_timeout:
            g.trac_bind, g.w_g_prev = False, None
            return
        wg = ground[0]
        if g.w_g_prev is not None:
            g.dw_g += dt / (0.1 + dt) * ((wg - g.w_g_prev) / dt - g.dw_g)
        g.w_g_prev = wg
        d = g.s
        sigma = d * (g.w_hat - wg)
        b = max(s.lambda_max * abs(wg), s.dw_min) - sigma
        cap = (s.alpha_t * b + d * g.dw_g + d * (s.a * g.w_hat - g.d_hat)) / s.b0
        g.u_t = d * max(cap, 0.0)
        edge = g.hi if d > 0 else g.lo
        if d * g.u_t < d * edge:
            if d > 0:
                g.hi = max(g.u_t, g.lo)
            else:
                g.lo = min(g.u_t, g.hi)
