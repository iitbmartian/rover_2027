from rover_motor_model.motor_model import MotorModel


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

    def of(self, duties, speeds):
        """(steering, driving) torques of the duties (-1 to 1), with the joint signs."""
        steer, drive = [], []
        for wheel in self._order:
            for kind, out in (("steer", steer), ("drive", drive)):
                joint = f"{wheel}_{kind}"
                speed = 0.0 if self._back_emf_in_physics else speeds.get(joint, 0.0)
                torque = MotorModel.torque(self._motors[kind], duties[joint], speed)
                out.append(self._maps[joint].sign * torque)
        return steer, drive
