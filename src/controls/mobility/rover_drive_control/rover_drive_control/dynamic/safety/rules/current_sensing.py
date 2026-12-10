"""Which current heats the motor model: the board's sensor while it is fresh, else the model.

The sensor reading is low passed over meas_tau, which removes most of its noise before squaring.
The ratio measured / modelled (k, slow, 0.5 to 2) corrects the model when the allowed current
becomes a duty window. Measured and modelled current that disagree by more than
max(xcheck_abs, xcheck_rel * model) for xcheck_time are reported: a sensor fault or a wrong
motor model.
"""


class CurrentSensing:
    @staticmethod
    def heating(t, joint, s, g, reading, dt):
        """|current| A that heats the model. reading: (A, time of reading) or None."""
        est = abs(g.i_est)
        if not s.use_measured or reading is None or t - reading[1] > s.meas_timeout:
            g.src = "model"
            return est
        a = dt / (s.meas_tau + dt)
        r = abs(reading[0])
        g.i_meas_f = r if g.i_meas_f is None else g.i_meas_f + a * (r - g.i_meas_f)
        g.src = "sensor"
        if est >= s.k_min_current:
            ratio = min(2.0, max(0.5, g.i_meas_f / est))
            g.k += dt / (s.k_tau + dt) * (ratio - g.k)
        off = abs(g.i_meas_f - est) > max(s.xcheck_abs, s.xcheck_rel * est)
        g.t_mis = g.t_mis + dt if off else max(0.0, g.t_mis - dt)
        if g.t_mis >= s.xcheck_time and not g.mismatch:
            g.mismatch = True
            g.note(
                t,
                joint,
                f"current sensor {g.i_meas_f:.1f} A vs model {est:.1f} A for "
                f"{s.xcheck_time:g} s: sensor fault or wrong motor model",
            )
        elif g.t_mis == 0.0 and g.mismatch:
            g.mismatch = False
            g.note(t, joint, "current sensor and model agree again")
        return g.i_meas_f
