"""A joint with inertia and friction, driven by a motor."""

import math

from rover_node_kit.values.numbers import Numbers

from rover_drive_adapter.motor.motor_model import MotorModel


class JointPlant:
    """One joint: J * domega = torque - viscous * omega - coulomb * sign(omega).

    pos (rad) and vel (rad/s) are its state.

    Example:
        joint = JointPlant(DRIVE_MOTOR, DRIVE_PLANT)
        joint.step(0.5, 0.01)
    """

    def __init__(self, motor, plant):
        self.m, self.p = motor, plant
        self.pos = 0.0
        self.vel = 0.0

    def step(self, u, dt, load_torque=0.0):
        """Advance dt seconds with duty u."""
        torque = MotorModel.torque(self.m, u, self.vel) + load_torque
        # stopped and not able to beat dry friction: stay stopped
        if abs(self.vel) < 1e-3 and abs(torque) <= self.p.coulomb:
            self.vel = 0.0
            return
        v0 = self.vel
        friction = self.p.viscous * v0 + math.copysign(self.p.coulomb, v0 if v0 != 0.0 else torque)
        self.vel += (torque - friction) / self.p.inertia * dt
        if v0 != 0.0 and self.vel * v0 < 0.0 and abs(torque) <= self.p.coulomb:
            self.vel = 0.0  # dry friction stops a joint, it cannot reverse it
        self.pos += self.vel * dt
        if self.pos < self.p.pos_min or self.pos > self.p.pos_max:
            self.pos = Numbers.clamp(self.pos, self.p.pos_min, self.p.pos_max)
            self.vel = 0.0
