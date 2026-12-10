"""PlantModel -> PidGains with SIMC (Skogestad 2003), and the feedforward the model implies.

One knob: tc, the closed loop time constant, tc_ratio x the effective delay (theta + Ts/2, the
controller's own sample and hold), at least tc_min.
  fopdt (drive):       kp = tau' / (K (tc + th)),  Ti = min(tau', 4 (tc + th)),  tau' = tau + th/3
                       (improved SIMC, Grimholt and Skogestad 2012)
  integrating (steer): kp = 1 / (K (tc + th)),  Ti = 4 (tc + th); with a lag tau2 clearly above
                       the delay a series PID with Td = tau2, turned into the parallel form; else
                       the lag is folded into the delay and it stays PI.
ti_rule slow and slower make the integral 2 and 4 times weaker (less overshoot on ramps with exact
feedforward). Feedforward: drive kv = 1/K, ks = friction; steering kr = 1/K, kf = kf_frac x friction
with friction_ff. Every other field is copied from the base gains.
two_dof: the 2-DOF reference is what the feedforward should achieve: the delay plus one sample,
and the lag. predictor (drive, a delay of one sample or more): a Smith predictor with the model,
and the PI designed for the plant without its delay.
"""

import dataclasses


class SimcRules:
    """Example:
    gains = SimcRules.gains(model, base, settings, tc_ratio=1.5, ti_rule="simc")
    """

    @staticmethod
    def effective_delay(model):
        return model.theta + 0.5 * model.Ts

    @staticmethod
    def gains(model, base, s, tc_ratio, ti_rule):
        """s: TuneSettings (tc_min, use_derivative, two_dof, friction_ff, kf_*, predictor)."""
        if ti_rule not in ("simc", "slow", "slower"):
            raise ValueError(ti_rule)
        if model.K <= 0.0:
            raise ValueError("SIMC needs a positive plant gain")
        use_sp = s.predictor and model.kind == "fopdt" and model.delay_steps >= 1
        full = model
        if use_sp:
            model = dataclasses.replace(model, theta=0.0)
        th = SimcRules.effective_delay(model)
        g = {"sp_k": 0.0, "sp_tau": 0.0, "sp_delay": 0.0}
        if use_sp:
            g = {"sp_k": full.K, "sp_tau": full.tau, "sp_delay": full.theta}
        if s.two_dof:
            g.update(ref_delay=model.theta + model.Ts, ref_tau=model.tau)
        if model.kind == "fopdt":
            g.update(SimcRules._fopdt(model, th, s, tc_ratio, ti_rule))
        else:
            g.update(SimcRules._integrating(model, th, s, tc_ratio, ti_rule))
            g["kr"] = 1.0 / model.K
            if s.friction_ff and model.friction > 0.01:
                g.update(kf=s.kf_frac * model.friction, kf_band=max(s.kf_band, base.deadzone))
        return dataclasses.replace(base, **g)

    @staticmethod
    def _fopdt(model, th, s, tc_ratio, ti_rule):
        tc = max(tc_ratio * th, s.tc_min)
        tau_e = model.tau + th / 3.0
        kp = tau_e / (model.K * (tc + th))
        ti = {
            "simc": min(tau_e, 4.0 * (tc + th)),
            "slow": 4.0 * (tc + th),
            "slower": 8.0 * (tc + th),
        }[ti_rule]
        return dict(kp=kp, ki=kp / ti, kd=0.0, kv=1.0 / model.K, ks=max(0.0, model.friction))

    @staticmethod
    def _integrating(model, th, s, tc_ratio, ti_rule):
        tau2 = model.tau
        slow = {"simc": 1.0, "slow": 2.0, "slower": 4.0}[ti_rule]
        if s.use_derivative and tau2 > max(th, 3.0 * model.Ts):
            tc = max(tc_ratio * th, s.tc_min)
            kc = 1.0 / (model.K * (tc + th))
            ti, td = slow * 4.0 * (tc + th), tau2
            kp = kc * (1.0 + td / ti)  # series -> parallel
            ti_p, td_p = ti + td, ti * td / (ti + td)
            return dict(kp=kp, ki=kp / ti_p, kd=kp * td_p)
        th_e = th + tau2
        tc = max(tc_ratio * th_e, s.tc_min)
        kc = 1.0 / (model.K * (tc + th_e))
        return dict(kp=kc, ki=kc / (slow * 4.0 * (tc + th_e)), kd=0.0)
