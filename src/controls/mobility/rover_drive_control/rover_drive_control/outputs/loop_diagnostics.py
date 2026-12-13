"""The controller state and every joint's loop as a DiagnosticArray."""

import os

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

DEBUG_TERMS = os.environ.get("ROVER_DEBUG_TERMS") == "1"


class LoopDiagnostics:
    """Publishes one status for the controller and one per joint. A wheel with old feedback is a
    warning, named in the controller status and on each of its joints.

    Example:
        LoopDiagnostics(node).send(node)
    """

    def __init__(self, node):
        self.publisher = node.create_publisher(DiagnosticArray, "status_report", 10)

    def send(self, controller):
        """controller: the wheel_controller node, read only."""
        array = DiagnosticArray()
        array.header.stamp = controller.get_clock().now().to_msg()
        array.status = [self._top(controller)]
        for joint, (error, _, saturated) in controller.ctl.status().items():
            status = DiagnosticStatus(name=f"mobility/{joint}", hardware_id="mobility")
            age = controller.stale.ages.get(joint)
            warn = (saturated and controller.state == "running") or age is not None
            status.level = DiagnosticStatus.WARN if warn else DiagnosticStatus.OK
            status.message = "saturated" if saturated else "ok"
            if age is not None:
                since = "yet" if age == float("inf") else f"for {age:.1f} s"
                status.message = f"no feedback {since}"
            setpoint = controller.inputs.setpoints.get(joint, 0.0)
            status.values = [
                KeyValue(key="setpoint", value=f"{setpoint:.4f}"),
                KeyValue(key="error", value=f"{error:.4f}"),
                KeyValue(key="effort", value=f"{controller.last_u.get(joint, 0.0):.3f}"),
            ]
            if (
                DEBUG_TERMS
            ):  # TEMP debug taps, ROVER_DEBUG_TERMS=1: the PID's terms before the safety filter
                ff, tp, ti, td, ua, raw, lo, hi = controller.ctl.pids[joint].terms
                pre = controller.ctl.pre_post.get(joint, 0.0)
                terms = (("t_ff", ff), ("t_p", tp), ("t_i", ti), ("t_d", td), ("t_uadd", ua))
                terms += (("t_raw", raw), ("t_lo", lo), ("t_hi", hi), ("t_prepost", pre))
                status.values += [KeyValue(key=k, value=f"{v:.4f}") for k, v in terms]
                if controller.dynamic is not None:
                    loops = controller.dynamic.loops
                    obs = loops.observers.get(joint)
                    if obs is not None and obs.z is not None:
                        status.values.append(KeyValue(key="eso_f", value=f"{obs.z[-1]:.4f}"))
                    # the two pushes that t_uadd adds: the slope term and the observer's duty
                    status.values += [
                        KeyValue(key="t_slope", value=f"{loops.last_ext.get(joint, 0.0):.4f}"),
                        KeyValue(key="t_eso", value=f"{loops.observed.get(joint, 0.0):.4f}"),
                    ]
            if controller.dynamic is not None:  # the safety filter's state of this joint
                values = controller.dynamic.joint_values(joint)
                status.values += [KeyValue(key=k, value=v) for k, v in values.items()]
                if values.get("guard_state", "ok") != "ok":
                    status.level = DiagnosticStatus.WARN
                    status.message = "guard: " + values["guard_state"]
            array.status.append(status)
        self.publisher.publish(array)

    @staticmethod
    def _top(controller):
        top = DiagnosticStatus(name="mobility/controller", hardware_id="mobility")
        running = controller.state == "running"
        stale = controller.stale.text()
        top.level = DiagnosticStatus.OK if running and not stale else DiagnosticStatus.WARN
        # a running drive says only what is wrong, as "fl: no feedback for 0.4 s"
        parts = (stale or controller.state,) if running else (controller.state, stale)
        top.message = "; ".join(part for part in parts if part)
        top.values = [
            KeyValue(key="brake", value=str(controller.brake)),
            KeyValue(key="stale_wheels", value=stale),
        ]
        return top
