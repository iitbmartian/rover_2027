"""DC motor and gearbox model.

The simulator adapters turn the effort u (PWM duty, -1 to 1) into joint torque with it, so a
simulated joint behaves like a voltage driven motor:

    torque = G * kt * (u * V - ke * G * omega) / R          omega is the joint speed
"""

from rover_node_kit.values.numbers import Numbers


class MotorModel:
    """Torque of a voltage driven motor, p being its MotorParams. Holds no state.

    Example:
        torque = MotorModel.torque(DRIVE_MOTOR, 0.5, 2.0)
    """

    @staticmethod
    def torque(p, u, omega):
        """N m at the joint for duty u (-1 to 1) at joint speed omega (rad/s)."""
        u = Numbers.clamp(u, -1.0, 1.0)
        current = (u * p.v_bus - p.ke * p.gear_ratio * omega) / p.resistance
        torque = p.gear_ratio * p.kt * current * p.efficiency
        return Numbers.clamp(torque, -p.max_torque, p.max_torque)

    @staticmethod
    def back_emf_damping(p):
        """The back-EMF as a damping, N m s/rad: the torque each rad/s of joint speed takes."""
        return p.gear_ratio**2 * p.kt * p.ke * p.efficiency / p.resistance
