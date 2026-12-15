from rover_teleop.mapping.teleop_context import Gain, TeleopContext


class DriveContext:
    """The drive base: the gains of the roles that mobility gives to the sticks and keys.

    The top values are parameters. max_speed, max_yaw_rate and max_spin_rate come from
    configs/mobility/limits.yaml, the one home of the rover's limits, and
    max_steer_rate from config/contexts/drive.yaml.

    Example:
        >>> DriveContext.make().gains["speed"].limit
        'max_speed'
    """

    @staticmethod
    def make():
        """The context as a TeleopContext."""
        return TeleopContext(
            "drive",
            {
                "speed": Gain("max_speed", scaled=True, boosted=True),
                # ackermann: left stays left in reverse, so the rear swings left, as in a car
                "yaw": Gain("max_yaw_rate", scaled=True, follows_travel=True),
                "spin": Gain("max_spin_rate", scaled=True, boosted=True),
                "aim": Gain("max_steer_rate", jog=True),
            },
        )
