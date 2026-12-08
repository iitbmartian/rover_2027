"""Motor and joint settings of a node, its parameters over the defaults."""

import math

from rover_node_kit.node.parameters import NodeParameters

from rover_drive_adapter.motor.motor_settings import MotorParams, PlantParams


class MotorParameters:
    """Reads prefix.* parameters over given defaults. Holds no state.

    Example:
        drive = MotorParameters.motor(node, "drive_motor", DRIVE_MOTOR)
    """

    @staticmethod
    def motor(node, prefix, defaults):
        """MotorParams. ValueError for a value out of range."""
        values = dict(vars(defaults))
        for key, value in NodeParameters.group(node, prefix).items():
            if key not in values:
                continue
            value = float(value)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"parameter {prefix}.{key} must be finite and not negative")
            values[key] = value
        p = MotorParams(**values)
        for name in ("resistance", "ke", "gear_ratio"):
            if not getattr(p, name) > 0.0:
                raise ValueError(f"parameter {prefix}.{name} must be greater than zero")
        return p

    @staticmethod
    def plant(node, prefix, defaults):
        """PlantParams. The end stops stay those of the defaults."""
        got = NodeParameters.group(node, prefix)
        values = dict(vars(defaults))
        for key in ("inertia", "viscous", "coulomb"):
            if key in got:
                value = float(got[key])
                if not math.isfinite(value) or value < 0.0 or (key == "inertia" and value == 0.0):
                    raise ValueError(f"parameter {prefix}.{key} is out of range: {value}")
                values[key] = value
        return PlantParams(**values)
