"""A parameter page with sample rows, for FakeHub (`rover panel --demo`) and tests."""

from params.param_page import CAN, LIVE, PROGRAM, REBUILD

APPLIED, REFUSED = "applied", "refused"


class FakeParamPage:
    """A parameter page with a few sample rows, for FakeHub and tests. It follows ParamPage's
    rules: apply and save refuse a value that needs a restart, a negative number is refused.

    Example:
        page = FakeParamPage()
        page.save([{"id": "limits|max_speed", "value": 1.2}])
    """

    def __init__(self):
        self.rows = {}
        for place, name, value, nodes, kind, comment, running in self.SAMPLE:
            row_id = f"cfg/{place}|{name}"
            self.rows[row_id] = {
                "id": row_id,
                "place": place,
                "name": name,
                "value": value,
                "file": f"configs/{place.split(' / ')[0].lower()}.yaml",
                "nodes": list(nodes),
                "kind": kind,
                "comment": comment,
                "running": value if running is None and kind == LIVE else running,
            }
        self.calls = []
        self.waiting = ""

    SAMPLE = (
        (
            "Drive / Limits",
            "max_speed",
            1.5,
            ("limits",),
            LIVE,
            "fastest the rover may go, m/s",
            1.2,
        ),
        ("Drive / Limits", "max_turn", 0.8, ("limits",), LIVE, "fastest turn, rad/s", None),
        ("Drive / Wheel loops", "steer.kp", 2.5, ("wheel_loops",), LIVE, "steering P gain", None),
        ("Drive / Wheel loops", "steer.ki", 0.1, ("wheel_loops",), LIVE, "steering I gain", None),
        (
            "Drive / Wheel loops",
            "drive.kp",
            1.8,
            ("wheel_loops",),
            LIVE,
            "wheel speed P gain",
            None,
        ),
        ("Drive / Wheel loops", "enabled", True, ("wheel_loops",), LIVE, "loops on or off", None),
        (
            "Wheel joints",
            "duty_limit",
            0.9,
            ("wheel_joints",),
            REBUILD,
            "largest duty",
            0.9,
        ),
        (
            "Drive / Who drives",
            "use_stamped",
            True,
            ("twist_mux",),
            PROGRAM,
            "stamped twists in and out",
            True,
        ),
        (
            "Arm / Limits",
            "joint_speed",
            [0.5, 0.5, 0.3],
            ("arm_driver",),
            LIVE,
            "joint speeds",
            None,
        ),
        ("Operator / Gamepad", "deadzone", 0.1, ("teleop_joy",), LIVE, "stick dead zone", None),
        ("CAN / Buses", "can0.bitrate", 1000000, ("CAN system",), CAN, "bit rate of can0", None),
        (
            "Power and computers / Limits",
            "cpu_temperature.warn",
            70.0,
            ("computer_health",),
            LIVE,
            "warn below",
            None,
        ),
    )

    def view(self):
        return {
            "problem": "",
            "waiting": self.waiting,
            "rows": [dict(r) for r in self.rows.values()],
        }

    def change_file(self, row_id, value):
        """Somebody edits the file by hand."""
        self.rows[row_id]["value"] = value

    def apply(self, changes):
        self.calls.append(("apply", changes))
        return self._take(changes, live_only=True, write=False)

    def save(self, changes):
        self.calls.append(("save", changes))
        return self._take(changes, live_only=True, write=True)

    def restart(self, changes):
        self.calls.append(("restart", changes))
        return self._take(changes, live_only=False, write=True)

    def _take(self, changes, live_only, write):
        stuck = [self.rows[c["id"]]["name"] for c in changes if self.rows[c["id"]]["kind"] != LIVE]
        if live_only and stuck:
            raise ValueError(f"needs a restart: {', '.join(stuck)}")
        out = []
        for change in changes:
            row, value = self.rows[change["id"]], change["value"]
            if isinstance(value, int | float) and not isinstance(value, bool) and value < 0:
                reason = f"{row['nodes'][0]}: {value} is below the smallest value 0"
                out.append(dict(id=row["id"], name=row["name"], result=REFUSED, reason=reason))
                continue
            row["running"] = value
            if write:
                row["value"] = value
            out.append(dict(id=row["id"], name=row["name"], result=APPLIED, reason=""))
        return out
