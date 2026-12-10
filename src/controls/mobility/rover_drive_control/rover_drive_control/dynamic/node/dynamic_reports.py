"""The dynamic mode's state as messages, and the guard's values for each joint's diagnostics."""

import math

from rover_msgs.msg import DriveGuard, DriveSlip, SlopeEstimate, WheelSlip

ALARMS = {None: DriveGuard.NONE, "alarm": DriveGuard.ALARM, "retreat": DriveGuard.RETRACE}
ALARMS["hold"] = DriveGuard.HOLD


class DynamicReports:
    """Builds the messages. Holds no state.

    Example:
        msg = DynamicReports.guard(guard, park, stamp)
    """

    @staticmethod
    def guard(guard, park, stamp):
        msg = DriveGuard()
        msg.header.stamp = stamp
        alarm = park.alarm if park is not None else None
        msg.alarm = ALARMS[alarm["state"] if alarm else None]
        msg.reason = alarm["reason"] if alarm else ""
        msg.cannot_progress = guard.overloaded()
        msg.hot_holds = guard.hot_holds()
        return msg

    @staticmethod
    def slip(out, stamp):
        msg = DriveSlip(
            any=bool(out["any"]), vehicle=bool(out["vehicle"]), stuck=bool(out["stuck"])
        )
        msg.header.stamp = stamp
        msg.reference_vx, msg.reference_vy = (float(v) for v in out["v_ref"])
        msg.wheels = [
            WheelSlip(
                wheel=w,
                slipping=bool(flag),
                slip_ratio=float(out["ratio"].get(w, math.nan)),
                residual=float(out["resid"].get(w, math.nan)),
                ground_speed=float(out["ground"].get(w, math.nan)),
            )
            for w, flag in out["wheel"].items()
        ]
        return msg

    @staticmethod
    def slope(terrain, stamp):
        est, term = terrain.estimator, terrain.term
        msg = SlopeEstimate(ready=est.ready, trust=float(est.trust))
        msg.header.stamp = stamp
        msg.pitch, msg.roll = (float(a) for a in est.pitch_roll()) if est.ready else (math.nan,) * 2
        msg.k_slope = float(term.k_slope)
        msg.cg_height = float(term.cg_height)
        msg.learned = terrain.calibrator.updates if terrain.calibrator is not None else 0
        duty = terrain.duty.values()
        msg.max_duty = float(max(duty, key=abs)) if duty else 0.0
        return msg

    @staticmethod
    def joint_values(guard, joint):
        """{key: text} of the guard for one joint's status, or {} when it does not watch it."""
        g = guard.j.get(joint)
        if g is None:
            return {}
        return {
            "guard_state": g.state,
            "current": f"{g.current:.2f}",
            "current_source": "sensor" if g.src == "sensor" else "model",
            "heat": f"{g.heat:.3f}",
            "duty_low": f"{g.lo:.3f}",
            "duty_high": f"{g.hi:.3f}",
            "traction_limited": str(g.trac_bind),
            "sensor_mismatch": str(g.mismatch),
        }

    @staticmethod
    def log(logger, guard, park):
        """The guard's and the park supervisor's events, once each."""
        for _, joint, before, after, why in guard.pop_events():
            text = f"guard {joint}: {before} -> {after} ({why})"
            # one call site per severity: rclpy keeps one severity for each line that logs
            if after in ("limited", "overload", "hold_hot"):
                logger.warn(text)
            else:
                logger.info(text)
        for kind, text in park.events:
            if kind in ("overload", "parked_hot"):
                logger.error(text)
            else:
                logger.info(text)
        park.events.clear()
