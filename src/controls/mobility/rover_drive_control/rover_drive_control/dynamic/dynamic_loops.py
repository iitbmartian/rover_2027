"""The dynamic mode around the eight loops, one tick at a time. No ROS.

Each tick, in this order:
1. the park supervisor may take over the setpoints (a retrace or a hold, see safety/)
2. the slope term from outside is added to the drive loops
3. the disturbance observers are fed the last duty without that term, and add their duty
4. the safety filter gives each loop its duty window, from the last duty and the speeds
5. the loops run (WheelController), the filter's hard rule after each drive loop
"""

from rover_drive_kinematics.angles.wrap import Angles


class DynamicLoops:
    """Example:
    dyn = DynamicLoops(loops, wheels, observers={"fl_steer": obs}, guard=guard, park=park)
    u = dyn.update(setpoints, positions, velocities, dt, rates, slope={"fl_drive": 0.1})
    """

    def __init__(self, loops, wheels, observers=None, drive_observer=None, guard=None, park=None):
        """observers {joint: DisturbanceObserver}; drive_observer: one DisturbanceObserver on the
        mean of the drive wheels (the chassis couples them); guard: CbfFilter; park:
        ParkSupervisor, needs the guard."""
        self.loops = loops
        self.wheels = list(wheels)
        self.observers = dict(observers or {})
        self.drive_observer = drive_observer
        self.guard, self.park = guard, park
        self.reset()

    def reset(self):
        """Fresh loops and observers, and the park supervisor without its alarm or retreat, so no
        retreat outlives an e-stop or a stop. The guard keeps its heat: a motor does not cool
        on a restart."""
        self.loops.reset()
        for obs in self.observers.values():
            obs.reset()
        if self.drive_observer is not None:
            self.drive_observer.reset()
        if self.park is not None:
            self.park.reset()
        self.last_u, self.last_ext = {}, {}
        self.observed = {}  # joint -> the observer's last duty, for diagnostics

    def update(self, setpoints, positions, velocities, dt, rates=None, stale=(), slope=None):
        """slope {drive joint: duty} from outside. -> {joint: u}."""
        rates = rates or {}
        g = self.guard
        if g is not None and self.park is not None:
            setpoints = self.park.step(g, setpoints, velocities, self.last_u, dt)
        ext = dict(slope or {})
        added = dict(ext)
        self._observe(setpoints, positions, velocities, rates, dt, added)
        windows, post = {}, None
        if g is not None:
            windows = g.update(dt, self.last_u, velocities, *self._asked(setpoints, positions))
            post = g.post
        out = self.loops.update(
            setpoints, positions, velocities, dt, rates, stale, added, windows, post=post
        )
        self.last_u, self.last_ext = dict(out), ext
        return out

    def _observe(self, setpoints, positions, velocities, rates, dt, added):
        for j, obs in self.observers.items():
            meas = positions.get(j) if j.endswith("_steer") else velocities.get(j)
            if meas is None:
                continue
            hold = j in setpoints and obs.in_hold(setpoints[j] - meas, rates.get(j, 0.0))
            u_model = self.last_u.get(j, 0.0) - self.last_ext.get(j, 0.0)
            self.observed[j] = obs.update(meas, u_model, dt, freeze=hold)
            added[j] = added.get(j, 0.0) + self.observed[j]
        obs = self.drive_observer
        drives = [f"{w}_drive" for w in self.wheels if f"{w}_drive" in velocities]
        if obs is None or not drives:
            return
        # parked: frozen, at standstill friction breaks the model and the estimate drifts
        parked = all(abs(setpoints.get(j, 0.0)) < 1e-3 for j in drives)
        mean_v = sum(velocities[j] for j in drives) / len(drives)
        u_model = sum(self.last_u.get(j, 0.0) - self.last_ext.get(j, 0.0) for j in drives)
        u = obs.update(mean_v, u_model / len(drives), dt, freeze=parked)
        for j in drives:
            self.observed[j] = u
            added[j] = added.get(j, 0.0) + u

    def _asked(self, setpoints, positions):
        """(wants_move, direction, targets) of each joint, for the safety filter."""
        settings = self.guard.settings  # the joints the guard watches
        want, sign, target = {}, {}, {}
        for w in self.wheels:
            s, d = f"{w}_steer", f"{w}_drive"
            if s in settings and s in setpoints and s in positions:
                e = Angles.wrap(setpoints[s] - positions[s])
                want[s] = abs(e) >= settings[s].err_min
                sign[s] = 1 if e > 0 else -1 if e < 0 else 0
            if d in settings:
                v = setpoints.get(d, 0.0)
                want[d] = abs(v) >= settings[d].move_min
                sign[d] = 1 if v > 0 else -1 if v < 0 else 0
                target[d] = abs(v)
        return want, sign, target
