"""The driving cases of the guard batch: normal driving, where an alarm is a false alarm, and
overloads, where it must come. Loads follow the rover's drive motor (rover_motors.yaml)."""

import math

from wheel_plant import MASS, G

R_W = 0.15  # m
GRAV_MAX = MASS / 4 * G * R_W  # N m on one wheel on a vertical wall
RAMP = 5.5  # rad/s^2, as swerve_kinematics ramps the speed
V_MAX = 4.0  # rad/s, 0.6 m/s


class GuardCases:
    @staticmethod
    def make(rng, normal, motor, i_cont):
        """motor: the nominal drive Motor; i_cont: the guard's continuous rating, A."""
        c = {"normal": normal, "seed": rng.randrange(1 << 30)}
        c["v_bus"] = rng.uniform(20.0, 26.5)  # the real battery against the guard's 24 V
        c["r_scale"] = rng.uniform(0.75, 1.3)  # the real winding against the nominal one
        c["noise"] = rng.choice([0.0, 0.02, 0.05])
        c["hold"] = rng.choice([1, 1, 5])  # feedback every step, or held for 5 (20 Hz)
        c["delay"] = rng.choice([0, 1, 3, 5])
        if normal:
            c["slope"] = rng.choice([0.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0])
            c["kind"] = rng.choice(["climb", "stopgo", "reverse", "step_reverse", "descend"])
            c["v"] = rng.uniform(0.7, 3.5)
            c["extra"] = rng.choice(["none", "none", "none", "wall", "curb", "slip"])
            c["load"] = GRAV_MAX * math.sin(math.radians(c["slope"]))
            return c
        c.update(kind="climb", v=rng.uniform(1.5, 3.0), extra="none", slope=None)
        per_amp = motor.gear * motor.kt * motor.efficiency  # N m per A at the joint
        if rng.random() < 0.5:  # more than the motor can give
            stall = per_amp * c["v_bus"] / (motor.resistance * c["r_scale"])
            c["load"] = rng.uniform(1.05, 1.4) * stall
            c["over"] = "stall"
        else:  # a climb the heat budget cannot hold
            c["load"] = rng.uniform(1.3, 1.8) * i_cont * per_amp
            c["over"] = "heat"
        return c

    @staticmethod
    def profile(c, rng):
        """[(duration s, target rad/s, ramped)]."""
        kind, v = c["kind"], c["v"]
        if not c["normal"]:
            return [(1.0, 0.0, True), (150.0, v, True)]
        if kind == "climb":
            return [(1.0, 0.0, True), (rng.uniform(8, 20), v, True), (3.0, 0.0, True)]
        if kind == "stopgo":
            out = [(1.0, 0.0, True)]
            for _ in range(rng.randint(2, 4)):
                out += [(rng.uniform(2, 6), v, True), (rng.uniform(1, 4), 0.0, True)]
            return out
        if kind == "reverse":
            return [
                (1.0, 0.0, True),
                (rng.uniform(3, 6), v, True),
                (rng.uniform(3, 6), -v, True),
                (rng.uniform(2, 5), v, True),
                (2.0, 0.0, True),
            ]
        if kind == "step_reverse":  # the tuner's steps, not ramped
            a = rng.uniform(1.0, 3.0)
            return (
                [(1.0, 0.0, False)]
                + [(1.2, s * a, False) for s in (1, -1, 1, -1)]
                + [(2.0, 0.0, False)]
            )
        return [(1.0, 0.0, True), (rng.uniform(6, 15), -v, True), (3.0, 0.0, True)]  # descend
