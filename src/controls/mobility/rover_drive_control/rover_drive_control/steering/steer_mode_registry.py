"""The steering modes the drive offers and what each asks of the operator. No ROS."""

from dataclasses import dataclass

# What one operator axis may mean: a speed, a body yaw rate, a spin rate, a steering rate, or none.
ROLES = ("speed", "yaw", "spin", "aim", "none")


@dataclass(frozen=True)
class SteerModeSpec:
    """One mode and the roles of (linear x, linear y, angular z).

    Example:
        SteerModeSpec("crab", ("speed", "speed", "none"))
    """

    name: str
    roles: tuple


class SteerModeRegistry:
    """The modes in the order an operator steps through them. Defined once, here, from
    configs/mobility/nodes/steering.yaml; every other package learns them from mobility/steer_modes.

    Example:
        registry = SteerModeRegistry.from_settings(
            ["crab", "spot"],
            {"crab": ["speed", "speed", "none"], "spot": ["none", "none", "spin"]},
            solver_modes=("ackermann", "crab", "spot", "explicit"),
        )
        registry.canonical(" Crab ")  # "crab"
    """

    def __init__(self, specs):
        self._specs = {spec.name: spec for spec in specs}

    @classmethod
    def from_settings(cls, order, roles_of, solver_modes):
        """Build from the `modes` list and the `mode_map.<mode>` lists of the parameter file.

        A ValueError names the setting that cannot work."""
        if not order:
            raise ValueError("parameter modes is empty: list the steering modes")
        specs = []
        for name in order:
            if any(spec.name == name for spec in specs):
                raise ValueError(f"parameter modes lists {name} twice")
            if name not in solver_modes:
                raise ValueError(f"parameter modes: {name} is not one of {tuple(solver_modes)}")
            roles = tuple(roles_of.get(name) or ())
            if len(roles) != 3:
                raise ValueError(f"parameter mode_map.{name}: need 3 roles, got {roles}")
            bad = [role for role in roles if role not in ROLES]
            if bad:
                raise ValueError(f"parameter mode_map.{name}: {bad[0]} is not one of {ROLES}")
            specs.append(SteerModeSpec(name, roles))
        return cls(specs)

    @property
    def names(self):
        """The mode names in their order."""
        return tuple(self._specs)

    def roles(self, name):
        """The roles of (linear x, linear y, angular z) in a mode."""
        return self._specs[name].roles

    def rows(self):
        """(name, linear x, linear y, angular z) of every mode, for the published list."""
        return tuple((spec.name, *spec.roles) for spec in self._specs.values())

    def canonical(self, name):
        """The mode a request means, ignoring case and spaces. ValueError when it is not offered."""
        key = name.strip().lower()
        if key not in self._specs:
            raise ValueError(f"unknown steer mode '{name}', expected one of {self.names}")
        return key
