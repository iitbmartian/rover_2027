"""The controller state and every joint's loop as a DiagnosticArray."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


class LoopDiagnostics:
    """Publishes one status for the controller and one per joint.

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
            warn = saturated and controller.state == "running"
            status.level = DiagnosticStatus.WARN if warn else DiagnosticStatus.OK
            status.message = "saturated" if saturated else "ok"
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
        top.level = DiagnosticStatus.OK if running else DiagnosticStatus.WARN
        top.message = controller.state
        top.values = [
            KeyValue(key="armed", value=str(controller.armed)),
            KeyValue(key="estop", value=str(controller.estop)),
        ]
        return top
