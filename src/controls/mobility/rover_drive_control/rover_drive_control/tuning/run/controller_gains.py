"""wheel_controller's gains, read and set through its parameters (it needs gain_changes true)."""

from rcl_interfaces.msg import ParameterType
from rclpy.parameter import Parameter
from rover_drive_joints.joint_names import JOINTS, STEER_JOINTS

from rover_drive_control.pid.pid_gains import GAIN_FIELDS, PidGains
from rover_drive_control.tuning.run.fit_job import TUNED_FIELDS

GROUPS = ("steer", "drive", *JOINTS)


class GainChange:
    """A set request on its way: done(), then result() -> (ok, why)."""

    def __init__(self, future):
        self.future = future

    def done(self):
        return self.future.done()

    def result(self):
        reply = self.future.result()
        if reply is None:
            return False, "no answer"
        return bool(reply.result.successful), reply.result.reason


class ControllerGains:
    """Example:
    gains = ControllerGains(AsyncParameterClient(node, "wheel_controller"))
    now = gains.current()  # None until the answer is in, then {joint: PidGains}
    change = gains.set({"fl_drive": new_gains})
    """

    def __init__(self, client):
        self.client = client
        self.names = [f"{g}.{f}" for g in GROUPS for f in GAIN_FIELDS]
        self.request = None

    def current(self):
        if self.request is None:
            if not self.client.services_are_ready():
                return None
            self.request = self.client.get_parameters(self.names)
            return None
        if not self.request.done():
            return None
        reply = self.request.result()
        self.request = None
        if reply is None:
            return None
        values = {}
        for name, value in zip(self.names, reply.values, strict=True):
            if value.type != ParameterType.PARAMETER_NOT_SET:
                values[name] = _value(value)
        return ControllerGains.resolve(values)

    @staticmethod
    def resolve(values):
        """{joint: PidGains} from {group.field: value}: the shared group, the joint's over it."""
        out = {}
        for joint in JOINTS:
            kind = "steer" if joint in STEER_JOINTS else "drive"
            g = {}
            for f in GAIN_FIELDS:
                for group in (kind, joint):
                    if f"{group}.{f}" in values:
                        g[f] = values[f"{group}.{f}"]
            out[joint] = PidGains(**g, angular=joint in STEER_JOINTS)
        return out

    def set(self, gains):
        """One atomic set of the tuned fields of each joint's own group."""
        params = [
            Parameter(f"{j}.{f}", Parameter.Type.DOUBLE, float(getattr(g, f)))
            for j, g in gains.items()
            for f in TUNED_FIELDS
        ]
        return GainChange(self.client.set_parameters_atomically(params))


def _value(msg):
    """A ParameterValue message as a Python number or None."""
    if msg.type == ParameterType.PARAMETER_DOUBLE:
        return msg.double_value
    if msg.type == ParameterType.PARAMETER_INTEGER:
        return float(msg.integer_value)
    return None
