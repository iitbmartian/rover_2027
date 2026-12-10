"""What the drive does when the safety filter reports a drive it cannot keep safe.

Overload (a drive asked to move cannot progress): an alarm for the planner, which knows what is
behind the rover; the setpoints are left alone. The alarm clears once the drive commands have been
about zero for quiet_time.

Parked hold overheating (the filter's HOLD_HOT: parked on a slope above the continuous rating,
heat budget nearly spent): an alarm, and with retrace on and when it is safe, the rover retraces
the path it just drove, never further than that ground and only if that is downhill (the hold
pushes the way the rover came up), until the load drops under on_ground x i_cont for t_ground, or
after max_travel, max_time, or a wheel overload. Then it holds still. Either way the alarm stays
until a drive command arrives: the operator or planner has taken over.
"""

from dataclasses import dataclass

from rover_drive_control.dynamic.safety.driven_path import DrivenPath
from rover_drive_control.dynamic.safety.park_retrace import ParkRetrace


@dataclass(frozen=True)
class ParkSettings:
    """configs/mobility/nodes/dynamic.yaml, group park; distances turned into wheel radians."""

    retrace: bool  # retrace the path just driven when a parked hold overheats
    speed: float  # rad/s of wheel speed while retracing
    on_ground: float  # load under this x i_cont counts as gentler ground
    t_ground: float  # s of that, while moving, ends the retrace
    max_travel: float  # rad of wheel travel at most
    max_time: float  # s at most
    quiet_time: float  # s of about zero drive commands that clears an overload alarm


class ParkSupervisor:
    """Example:
    park = ParkSupervisor(wheels, settings)
    setpoints = park.step(guard, setpoints, velocities, last_duty, dt)
    park.alarm  # None or {"state": "alarm" | "retreat" | "hold", "reason": ..., ...}
    """

    def __init__(self, wheels, settings):
        self.drives = [f"{w}_drive" for w in wheels]
        self.s = settings
        self.path = DrivenPath()
        self.alarm = None
        self.events = []  # (kind, message), for the node to log once

    def step(self, guard, setpoints, velocities, last_u, dt):
        """-> the setpoints to run: the given ones unless a retrace or hold has taken over."""
        move_min = {j: guard.settings[j].move_min for j in self.drives}
        over = [j for j in guard.overloaded() if j in self.drives]
        if self.alarm is None:
            self.path.track(setpoints, velocities, self.drives, move_min, dt)
            hot = [] if over else [j for j in guard.hot_holds() if j in self.drives]
            if hot:
                self._parked_alarm(guard, hot, last_u)
            elif over:
                self._overload_alarm(over, setpoints)
        a = self.alarm
        if a is None:
            return setpoints
        a["t"] += dt
        quiet = all(abs(setpoints.get(j, 0.0)) < move_min[j] for j in self.drives)
        if a.get("parked"):
            if not quiet:
                self._clear(
                    "parked-hold alarm acknowledged by a drive command; control handed back"
                )
                return setpoints
            if a["state"] == "alarm":
                return dict(setpoints)
            return ParkRetrace.step(self, guard, setpoints, velocities, dt)
        a["t_quiet"] = a["t_quiet"] + dt if quiet else 0.0
        if a["t_quiet"] >= self.s.quiet_time:
            self._clear("drive overload alarm cleared (stopped)")
        return dict(setpoints)

    def _overload_alarm(self, over, setpoints):
        big = max(1e-9, max(abs(setpoints.get(k, 0.0)) for k in self.drives))
        reason = (
            f"drive overload on {', '.join(over)}: the motors cannot climb here (stopped at their "
            "limit and pushed back); this position will overheat them"
        )
        self.alarm = dict(
            state="alarm",
            t=0.0,
            t_quiet=0.0,
            joints=over,
            reason=reason,
            dirs={j: setpoints.get(j, 0.0) / big for j in self.drives},
        )
        self.events.append(("overload", reason))

    def _parked_alarm(self, guard, hot, last_u):
        heat = max(guard.j[j].heat for j in hot)
        why_not, seg = ParkRetrace.refusal(self, hot, last_u)
        limit = 0.0 if why_not else min(self.s.max_travel, seg["driven"])
        reason = (
            f"parked hold on a slope is overheating ({', '.join(hot)}, heat {heat:.2f}; the hold "
            "draws more than the continuous rating)"
        )
        if why_not:
            reason += f"; NOT moving ({why_not}): operator, move the rover to flatter ground"
        else:
            reason += f"; retracing the path just driven (at most {limit:.2f} rad of wheel travel)"
        self.alarm = dict(
            state="alarm" if why_not else "retreat",
            parked=True,
            t=0.0,
            travel=0.0,
            limit=limit,
            t_ground=0.0,
            t_quiet=0.0,
            joints=hot,
            reason=reason,
            dirs=dict(seg["dirs"]) if seg else {},
            steer=dict(seg["steer"]) if seg else {},
        )
        self.events.append(("parked_hot", reason))
        for j in hot:
            guard.clear(j, "parked supervisor took over")

    def _clear(self, why):
        self.events.append(("clear", why))
        self.alarm = None

    def reset(self):
        self.path = DrivenPath()
        self.alarm = None
