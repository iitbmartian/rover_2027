"""The controller state and every joint's loop as a DiagnosticArray."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from rover_drive_control.outputs.state_output import StateOutput


class LoopDiagnostics:
    """Publishes one status for the controller and one per joint. A drive joint without a speed is a
    warning, named in the controller status and on the joint.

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
            unmeasured = joint in controller.missing
            warn = (saturated and controller.state == "running") or unmeasured
            status.level = DiagnosticStatus.WARN if warn else DiagnosticStatus.OK
            status.message = "saturated" if saturated else "ok"
            if unmeasured:
                status.message = "no speed, feed forward only"
            setpoint = controller.inputs.setpoints.get(joint, 0.0)
            status.values = [
                KeyValue(key="setpoint", value=f"{setpoint:.4f}"),
                KeyValue(key="error", value=f"{error:.4f}"),
                KeyValue(key="effort", value=f"{controller.last_u.get(joint, 0.0):.3f}"),
            ]
            array.status.append(status)
        self.publisher.publish(array)

    @staticmethod
    def _top(controller):
        top = DiagnosticStatus(name="mobility/controller", hardware_id="mobility")
        running = controller.state == "running"
        missing = StateOutput.missing_text(controller.missing)
        top.level = DiagnosticStatus.OK if running and not missing else DiagnosticStatus.WARN
        # a running drive says only what is wrong, as "fl_drive: no speed, feed forward only"
        parts = (missing or controller.state,) if running else (controller.state, missing)
        top.message = "; ".join(part for part in parts if part)
        top.values = [
            KeyValue(key="brake", value=str(controller.brake)),
            KeyValue(key="missing_speeds", value=",".join(controller.missing)),
        ]
        return top
