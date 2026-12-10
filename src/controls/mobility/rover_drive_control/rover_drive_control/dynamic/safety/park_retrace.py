"""The retrace of an overheating parked hold, and when it is refused."""


class ParkRetrace:
    @staticmethod
    def refusal(park, hot, last_u):
        """(why the rover may not retrace or None, the last path)."""
        seg = park.path.last
        if not park.s.retrace:
            return "retracing is off (park.retrace)", seg
        if seg is None or seg["driven"] <= 1e-3:
            return "no path just driven to retrace", seg
        # the hold must push the way the rover last drove (it came up that way)
        if not all(last_u.get(j, 0.0) * seg["dirs"].get(j, 0.0) > 0.0 for j in hot):
            return "retracing would go uphill", seg
        return None, seg

    @staticmethod
    def step(park, guard, setpoints, velocities, dt):
        """The setpoints while retracing or holding after it."""
        a, s, drives = park.alarm, park.s, park.drives
        sp = dict(setpoints)
        sp.update(a["steer"])  # steering held where it was
        if a["state"] == "retreat":
            for j in drives:
                sp[j] = -a["dirs"].get(j, 0) * s.speed
            vs = [abs(velocities.get(j, 0.0)) for j in drives]
            a["travel"] += sum(vs) / len(vs) * dt
            why = ParkRetrace._end(guard, a, s, drives, vs, dt)
            if why:
                a["state"], a["t_quiet"] = "hold", 0.0
                park.path.used(a["travel"])
                text = f"retreat ended ({why}); holding until a drive command takes over (operator)"
                park.events.append(("hold", text))
        if a["state"] == "hold":
            for j in drives:
                sp[j] = 0.0
        return sp

    @staticmethod
    def _end(guard, a, s, drives, vs, dt):
        cur = [abs(guard.j[j].current) for j in drives if j in guard.j]
        i_cont = min(guard.settings[j].i_cont for j in drives)
        light = cur and max(cur) < s.on_ground * i_cont
        moving = sum(vs) / len(vs) >= 0.5 * s.speed
        a["t_ground"] = a["t_ground"] + dt if (light and moving) else 0.0
        if a["t_ground"] >= s.t_ground:
            return "load back under the continuous rating: gentler ground"
        if a["travel"] >= a["limit"]:
            end = "the ground just driven over)" if a["limit"] < s.max_travel else "max_travel)"
            return f"retreat distance limit ({a['limit']:.2f} rad of wheel travel: " + end
        if a["t"] >= s.max_time:
            return f"retreat time limit ({s.max_time:g} s)"
        if any(guard.j[j].state == "overload" for j in drives if j in guard.j):
            return "a wheel stalled while backing down"
        return None
