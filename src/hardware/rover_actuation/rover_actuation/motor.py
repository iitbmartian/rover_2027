"""DC motor and gearbox model, and a joint with inertia and friction.

The simulator adapters turn the effort u (PWM duty, -1 to 1) into joint torque with it, so a
simulated joint behaves like a voltage driven motor:

    torque = G * kt * (u * V - ke * G * omega) / R          omega is the joint speed

The motor numbers are guesses until they are measured on the real motors.
"""

import math
from dataclasses import dataclass

from rover_ros_utils.numeric import clamp
from rover_ros_utils.params import group
from rover_ros_utils.rover_config import rover_motors

MOTORS = rover_motors()  # rover_description/config/rover_motors.yaml, the one home of the numbers


def shape_duty(u, deadband=0.0, max_duty=1.0, zero_eps=1e-3):
    """Effort -1 to 1 -> the duty of one target's actuator, -max_duty to max_duty.

    A non zero effort is scaled into [deadband, max_duty]: the smallest one starts at the static
    friction duty, an effort of 1 gives max_duty, so the controller still sees its full range.
    With no deadband and a max_duty of 1 the effort passes unchanged.
    An effort that is not finite gives no duty.
    """
    if not math.isfinite(u):
        return 0.0
    if deadband == 0.0 and max_duty >= 1.0:
        return clamp(u, -1.0, 1.0)
    if abs(u) < zero_eps:
        return 0.0
    sign = 1.0 if u > 0 else -1.0
    return sign * (deadband + (max_duty - deadband) * min(1.0, abs(u)))


def effort_gate(u, on, start=1e-3, stop=1e-3):
    """Hysteresis on the effort: True from |u| >= start, False below stop, else as before (on).

    The caller keeps `on` per joint. With start == stop it is the plain cut at that size.
    An effort of 0 or one that is not finite is always off.
    """
    if not math.isfinite(u) or u == 0.0:
        return False
    if abs(u) >= start:
        return True
    return on and abs(u) >= stop


def shape_duty_held(u, on, deadband=0.0, max_duty=1.0, start=1e-3, stop=1e-3):
    """shape_duty with the hysteresis of effort_gate: returns (duty, on) to keep for the next call.

    A parked wheel with a small noisy effort holds one of the two, it does not flip between zero
    and the deadband duty. With no deadband and a max_duty of 1 there is no step to hold.
    """
    if deadband == 0.0 and max_duty >= 1.0:
        return shape_duty(u, deadband, max_duty), False
    on = effort_gate(u, on, start, stop)
    return (shape_duty(u, deadband, max_duty, 0.0) if on else 0.0), on


@dataclass
class MotorParams:
    # the defaults are the drive motor of rover_motors.yaml
    v_bus: float = MOTORS["drive_motor"]["v_bus"]  # V
    gear_ratio: float = MOTORS["drive_motor"]["gear_ratio"]  # motor turns per joint turn
    kt: float = MOTORS["drive_motor"]["kt"]  # N m / A at the motor shaft
    ke: float = MOTORS["drive_motor"]["ke"]  # V s / rad at the motor shaft
    resistance: float = MOTORS["drive_motor"]["resistance"]  # ohm
    efficiency: float = MOTORS["drive_motor"]["efficiency"]
    max_torque: float = MOTORS["drive_motor"]["max_torque"]  # N m at the joint

    @property
    def no_load_speed(self):
        return self.v_bus / (self.ke * self.gear_ratio)

    @property
    def stall_torque(self):
        return self.gear_ratio * self.kt * self.v_bus / self.resistance * self.efficiency


DRIVE_MOTOR = MotorParams(**MOTORS["drive_motor"])
STEER_MOTOR = MotorParams(**MOTORS["steer_motor"])


def motor_torque(p, u, omega):
    u = clamp(u, -1.0, 1.0)
    current = (u * p.v_bus - p.ke * p.gear_ratio * omega) / p.resistance
    torque = p.gear_ratio * p.kt * current * p.efficiency
    return clamp(torque, -p.max_torque, p.max_torque)


def back_emf_damping(p):
    """The back-EMF as a damping, N m s/rad: how much torque each rad/s of joint speed takes."""
    return p.gear_ratio**2 * p.kt * p.ke * p.efficiency / p.resistance


def _from_parameters(node, prefix, defaults, cls):
    """cls with the node's prefix.* parameters over the defaults."""
    values = dict(vars(defaults))
    for key, value in group(node, prefix).items():
        if key not in values:
            continue
        value = float(value)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"parameter {prefix}.{key} must be finite and not negative")
        values[key] = value
    return cls(**values)


def motor_params(node, prefix, defaults):
    p = _from_parameters(node, prefix, defaults, MotorParams)
    for name in ("resistance", "ke", "gear_ratio"):
        if not getattr(p, name) > 0.0:
            raise ValueError(f"parameter {prefix}.{name} must be greater than zero")
    return p


@dataclass
class PlantParams:
    inertia: float = 0.3  # kg m^2 at the joint
    viscous: float = 0.5  # N m s / rad
    coulomb: float = 1.0  # N m, dry friction
    pos_min: float = -math.inf
    pos_max: float = math.inf


DRIVE_PLANT = PlantParams(**MOTORS["drive_plant"])
STEER_PLANT = PlantParams(**MOTORS["steer_plant"])


def plant_params(node, prefix, defaults):
    got = group(node, prefix)
    values = dict(vars(defaults))
    for key in ("inertia", "viscous", "coulomb"):
        if key in got:
            value = float(got[key])
            if not math.isfinite(value) or value < 0.0 or (key == "inertia" and value == 0.0):
                raise ValueError(f"parameter {prefix}.{key} is out of range: {value}")
            values[key] = value
    return PlantParams(**values)


class JointPlant:
    """One joint: J * domega = torque - viscous * omega - coulomb * sign(omega)."""

    def __init__(self, motor, plant):
        self.m, self.p = motor, plant
        self.pos = 0.0
        self.vel = 0.0

    def step(self, u, dt, load_torque=0.0):
        torque = motor_torque(self.m, u, self.vel) + load_torque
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
            self.pos = clamp(self.pos, self.p.pos_min, self.p.pos_max)
            self.vel = 0.0
