import dataclasses
import math


@dataclasses.dataclass(frozen=True)
class LinkConfig:
    """The numbers of one emulated link, as the `link.*` parameters give them.

    LinkConfig.from_dict({"fb_rate": 55.0, "fb_delay": 0.001}).is_zero()
    """

    fb_rate: float = 100.0  # Hz, encoder sample rate (0 = every sim state)
    fb_delay: float = 0.0  # s, sample -> controller
    fb_jitter: float = 0.0  # s, extra uniform [0, fb_jitter] per sample
    fb_drop: float = 0.0  # probability a sample never arrives
    cmd_delay: float = 0.0  # s, controller -> motor driver
    cmd_jitter: float = 0.0  # s, extra uniform [0, cmd_jitter] per command
    cmd_drop: float = 0.0  # probability a command never arrives
    steer_quant: float = 0.0  # rad, 0 = off
    drive_vel_mode: str = "instant"
    vel_noise: float = 0.0  # rad/s std
    seed: int = 1

    @classmethod
    def from_dict(cls, d):
        fields = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - fields
        if bad:
            raise ValueError(f"unknown link parameters: {sorted(bad)}")
        cfg = cls(**{k: v for k, v in d.items()})
        cfg.validate()
        return cfg

    def validate(self):
        for k in (
            "fb_rate",
            "fb_delay",
            "fb_jitter",
            "cmd_delay",
            "cmd_jitter",
            "steer_quant",
            "vel_noise",
        ):
            v = float(getattr(self, k))
            if not math.isfinite(v) or v < 0.0:
                raise ValueError(f"link.{k} = {v}: must be finite and >= 0")
        for k in ("fb_drop", "cmd_drop"):
            if not 0.0 <= float(getattr(self, k)) < 1.0:
                raise ValueError(f"link.{k} must be in [0, 1)")
        if self.drive_vel_mode not in ("instant", "diff"):
            raise ValueError("link.drive_vel_mode must be 'instant' or 'diff'")

    def is_zero(self):
        return (
            self.fb_delay == self.fb_jitter == self.cmd_delay == self.cmd_jitter == 0.0
            and self.fb_drop == self.cmd_drop == 0.0
        )
