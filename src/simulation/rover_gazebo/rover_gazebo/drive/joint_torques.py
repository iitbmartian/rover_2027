from rover_drive_adapter.motor.motor_model import MotorModel
from rover_node_kit.values.wheels import WHEELS


class JointTorques:
    """The two torque arrays (N m) the simulator's effort controllers take, in `order`.

    Without `back_emf_in_physics` the back-EMF is taken from each joint's speed (rad/s) here.

        torques = JointTorques(order, steer_motor, drive_motor, maps, True)
        steer, drive = torques.of(duties_by_joint, speeds_by_joint)
    """

    def __init__(self, order, steer_motor, drive_motor, maps, back_emf_in_physics):
        self._order = tuple(order)
        self._motors = {"steer": steer_motor, "drive": drive_motor}
        self._maps = maps
        self._back_emf_in_physics = back_emf_in_physics

    @staticmethod
    def joint_defaults(geometry):
        """Simulator name and sign of every joint, from the rover geometry."""
        out = {}
        for wheel, station in zip(WHEELS, geometry.stations, strict=True):
            out[f"{wheel}_steer"] = {"name": station.steer_joint, "sign": station.steer_sign}
            out[f"{wheel}_drive"] = {"name": station.drive_joint, "sign": station.drive_sign}
        return out

    def of(self, duties, speeds):
        """(steering, driving) torques of the duties (-1 to 1), with the joint signs."""
        steer, drive = [], []
        for wheel in self._order:
            for kind, out in (("steer", steer), ("drive", drive)):
                joint = f"{wheel}_{kind}"
                speed = 0.0 if self._back_emf_in_physics else speeds.get(joint, 0.0)
                torque = MotorModel.torque(self._motors[kind], duties[joint], speed)
                out.append(self._maps[joint].cmd_sign * torque)
        return steer, drive
