"""The motor and joint numbers, defaults from rover_description/config/rover_motors.yaml.

The motor numbers are guesses until they are measured on the real motors.
"""

import math
from dataclasses import dataclass

from rover_node_kit.values.rover_values import RoverValues

MOTORS = RoverValues.motors()  # rover_motors.yaml, the one home of the numbers


@dataclass(frozen=True)
class MotorParams:
    """A DC motor and its gearbox. The defaults are the drive motor of rover_motors.yaml.

    Example:
        speed = MotorParams(gear_ratio=100.0).no_load_speed
    """

    v_bus: float = MOTORS["drive_motor"]["v_bus"]  # V
    gear_ratio: float = MOTORS["drive_motor"]["gear_ratio"]  # motor turns per joint turn
    kt: float = MOTORS["drive_motor"]["kt"]  # N m / A at the motor shaft
    ke: float = MOTORS["drive_motor"]["ke"]  # V s / rad at the motor shaft
    resistance: float = MOTORS["drive_motor"]["resistance"]  # ohm
    efficiency: float = MOTORS["drive_motor"]["efficiency"]
    max_torque: float = MOTORS["drive_motor"]["max_torque"]  # N m at the joint

    @property
    def no_load_speed(self):
        """rad/s at the joint, full voltage."""
        return self.v_bus / (self.ke * self.gear_ratio)

    @property
    def stall_torque(self):
        """N m at the joint, full voltage, before the max_torque cap."""
        return self.gear_ratio * self.kt * self.v_bus / self.resistance * self.efficiency


@dataclass(frozen=True)
class PlantParams:
    """Inertia, friction and end stops of one joint.

    Example:
        steering = PlantParams(0.05, 2.0, 3.0, -1.75, 1.75)
    """

    inertia: float = 0.3  # kg m^2 at the joint
    viscous: float = 0.5  # N m s / rad
    coulomb: float = 1.0  # N m, dry friction
    pos_min: float = -math.inf
    pos_max: float = math.inf


DRIVE_MOTOR = MotorParams(**MOTORS["drive_motor"])
STEER_MOTOR = MotorParams(**MOTORS["steer_motor"])
DRIVE_PLANT = PlantParams(**MOTORS["drive_plant"])
STEER_PLANT = PlantParams(**MOTORS["steer_plant"])
