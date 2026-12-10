"""The dynamic mode's guard values per joint, taken from wheel_controller's diagnostics, for the
wheel rows of mobility/health. No ROS."""

KEYS = ("guard_state", "current", "current_source", "heat", "duty_low", "duty_high")
FLAGS = ("traction_limited", "sensor_mismatch")
PREFIX = "mobility/"


class GuardValues:
    """Keeps the last guard values of each joint; values older than max_age are dropped.

    Example:
        guard = GuardValues(max_age=2.0)
        guard.take([("mobility/fl_drive", {"guard_state": "ok", ...})], now)
        guard.of("fl", now)  # {"drive_guard_state": "ok", ...}
    """

    def __init__(self, max_age):
        self.max_age = max_age
        self.joints = {}  # joint -> (values, time)

    def take(self, statuses, now):
        """statuses: (name, {key: value}) pairs of one diagnostic array."""
        for name, values in statuses:
            if name.startswith(PREFIX) and "guard_state" in values:
                self.joints[name[len(PREFIX) :]] = (dict(values), now)

    def of(self, wheel, now):
        """{steer_<key>: text, drive_<key>: text} of a wheel, {} without fresh values."""
        out = {}
        for kind in ("steer", "drive"):
            entry = self.joints.get(f"{wheel}_{kind}")
            if entry is None or now - entry[1] > self.max_age:
                continue
            values = entry[0]
            for key in (*KEYS, *FLAGS):
                if key in values:
                    out[f"{kind}_{key}"] = values[key]
        return out

    @staticmethod
    def faults(values):
        """Words for a wheel's guard trouble, as "drive guard overload, drive sensor mismatch"."""
        words = []
        for kind in ("steer", "drive"):
            state = values.get(f"{kind}_guard_state", "ok")
            if state != "ok":
                words.append(f"{kind} guard {state}")
            for flag in FLAGS:
                if values.get(f"{kind}_{flag}") == "True":
                    words.append(f"{kind} {flag.replace('_', ' ')}")
        return words
