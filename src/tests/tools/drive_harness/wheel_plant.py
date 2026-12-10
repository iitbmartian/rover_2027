"""The true plant of the harness: one joint on a voltage driven DC motor, with Coulomb friction that
sticks, an outside load, and a measurement chain (delay of the duty, feedback held for some steps,
noise). It differs from what the code assumes on purpose: battery voltage and winding resistance
are drawn per case."""

import math
import random
from dataclasses import dataclass

from rover_node_kit.values.rover_values import RoverValues

MASS, G = 107.5, 9.80665  # kg, the rover; m/s^2


@dataclass(frozen=True)
class Motor:
    v_bus: float
    resistance: float
    kt: float
    ke: float
    gear: float
    efficiency: float
    max_torque: float

    @staticmethod
    def of(kind, v_bus=None, r_scale=1.0):
        """kind: drive or steer, from rover_description's rover_motors.yaml."""
        m = RoverValues.motors()[f"{kind}_motor"]
        return Motor(
            v_bus=m["v_bus"] if v_bus is None else v_bus,
            resistance=m["resistance"] * r_scale,
            kt=m["kt"],
            ke=m["ke"],
            gear=m["gear_ratio"],
            efficiency=m["efficiency"],
            max_torque=m["max_torque"],
        )

    def torque(self, u, w):
        """N m at the joint for duty u at joint speed w."""
        u = max(-1.0, min(1.0, u))
        i = (u * self.v_bus - self.ke * self.gear * w) / self.resistance
        t = self.gear * self.kt * self.efficiency * i
        return max(-self.max_torque, min(self.max_torque, t))


class WheelPlant:
    """Example:
    plant = WheelPlant(Motor.of("drive"), inertia=0.9, viscous=0.5, coulomb=2.0)
    plant.step(u=0.3, dt=0.001, load=-10.0)
    """

    def __init__(self, motor, inertia, viscous, coulomb):
        self.m, self.j, self.b, self.c = motor, inertia, viscous, coulomb
        self.pos = self.vel = 0.0

    def step(self, u, dt, load=0.0):
        tau = self.m.torque(u, self.vel) + load
        if abs(self.vel) < 1e-3 and abs(tau) <= self.c:
            self.vel = 0.0
            return
        v0 = self.vel
        friction = self.b * v0 + math.copysign(self.c, v0 if v0 != 0.0 else tau)
        self.vel += (tau - friction) / self.j * dt
        if v0 != 0.0 and self.vel * v0 < 0.0 and abs(tau) <= self.c:
            self.vel = 0.0
        self.pos += self.vel * dt


class Chain:
    """What the loop sees and sends: the duty delayed by `delay` steps, the measurement held for
    `hold` steps with noise added."""

    def __init__(self, delay, hold, noise, seed):
        self.duties = [0.0] * delay
        self.hold, self.noise = max(1, hold), noise
        self.rng = random.Random(seed)
        self.k, self.seen = 0, 0.0

    def send(self, u):
        self.duties.append(u)
        return self.duties.pop(0)

    def measure(self, value):
        if self.k % self.hold == 0:
            self.seen = value + (self.rng.gauss(0.0, self.noise) if self.noise else 0.0)
        self.k += 1
        return self.seen
