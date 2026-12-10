"""What the safety filter reports for the planner, and the parked hold check.

"Cannot progress": asked to move, the filter holds the PID back (heat window binding, actuator at
its clamp, or a conflict), and the averaged progress is below progress_frac of the command for
t_report (leaky timer). Cause "overload": a conflict for t_conflict (holding needs more than the
heat budget or full duty); "limited": a limit binds and the rover is held. The filter does not
retreat, probe or retry: the planner knows what is behind the rover.

Parked drives are never limited (releasing a hold on a slope rolls the rover). A parked drive that
holds above i_cont with its heat budget nearly spent is flagged HOLD_HOT instead.
"""

from rover_drive_control.dynamic.safety.rules.cbf_joint import HOLD_HOT, LIMITED, OK, OVERLOAD


class ProgressReport:
    @staticmethod
    def report(t, joint, s, g, conflict, dt):
        slow = g.prog_f < s.progress_frac * max(g.tgt, s.move_min)
        bad = g.s != 0 and g.binding and slow
        g.t_bad = g.t_bad + dt if bad else max(0.0, g.t_bad - dt)
        g.t_conf = g.t_conf + dt if (conflict and g.s != 0) else max(0.0, g.t_conf - dt)
        if g.state != OK:
            return
        if g.t_conf >= s.t_conflict:
            g.go(
                t,
                joint,
                OVERLOAD,
                f"roll-away needs more than the heat budget / full duty for {s.t_conflict:g} s "
                f"(heat {g.heat:.2f}): cannot hold or climb here",
            )
        elif g.t_bad >= s.t_report:
            limit = "traction" if g.trac_bind else "heat/clamp"
            g.go(
                t,
                joint,
                LIMITED,
                f"{limit} limit binds and no progress for {s.t_report:g} s "
                f"(heat {g.heat:.2f}): cannot progress",
            )

    @staticmethod
    def hold_check(t, joint, s, g, dt):
        """Parked: holding above i_cont with the heat budget nearly spent -> HOLD_HOT."""
        hot = abs(g.w_hat) < s.w_stall and abs(g.current) > s.i_cont and g.heat >= s.heat_hold
        if hot:
            g.t_hot += dt
            if g.state == OK and g.t_hot >= s.t_hold:
                g.go(
                    t,
                    joint,
                    HOLD_HOT,
                    f"parked hold at {abs(g.current):.0f} A (over the {s.i_cont:g} A rating), "
                    f"heat {g.heat:.2f}: it will overheat here",
                )
        else:
            g.t_hot = 0.0
            if g.state == HOLD_HOT and abs(g.current) <= s.i_cont:
                g.go(t, joint, OK, "hold back under the continuous rating")

    @staticmethod
    def slipping_hold(t, joint, s, g, over, dt):
        """Sliding back against the command, or roll-away beating traction, for t_slip_report."""
        g.t_slipc = g.t_slipc + dt if over else max(0.0, g.t_slipc - dt)
        if g.t_slipc >= s.t_slip_report and not g.slip_hold:
            g.slip_hold = True
            g.note(
                t,
                joint,
                "slipping, cannot hold: the rover slides back against the command (or "
                "roll-away needs more push than traction allows)",
            )
        elif g.t_slipc == 0.0 and g.slip_hold:
            g.slip_hold = False
