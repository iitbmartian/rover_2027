"""Settings of the red zone detector, filled from config/red_zone.yaml.

IRC 2027 (rulebook 3.0): any area or object marked red is a contaminated no-go zone, and each entry
costs 10% of the mission's points. The detector learns what today's soil looks like and flags
patches that are unlike it and redder than it, so no fixed colour threshold has to be tuned on site.
"""

import math
import typing
from dataclasses import dataclass, fields

# Per-patch features the soil model may use, the order of the columns of Grid.feats.
#   L       Lab lightness (0-100). Left out by default: shadows would look anomalous.
#   a       Lab a* (green to red), true units (about -128..127)
#   b       Lab b* (blue to yellow)
#   C       mean pixel chroma sqrt(a^2 + b^2)
#   hue     Lab hue angle atan2(b, a) in degrees. Red about 0-40, brown or orange soil about 45-75
#   S       HSV saturation (0-1)
#   logtex  log(1 + variance of the Laplacian): texture, roughness
FEATURE_NAMES = ("L", "a", "b", "C", "hue", "S", "logtex")
CALIBRATION_REGIONS = ("roi", "strip")

FRACTIONS = (
    "roi_top",
    "strip_top",
    "strip_x0",
    "strip_x1",
    "trim_frac",
    "red_frac_min",
    "ema_alpha",
    "confirm",
    "anchor_min_frac",
    "overlay_alpha",
)
POSITIVE = (
    "work_width",
    "patch",
    "gmm_k",
    "reg_covar",
    "samples_per_component",
    "min_sd_a",
    "min_cells",
    "update_every_s",
    "buffer_max",
    "pixel_buffer_frames",
    "update_pixel_samples",
    "anchor_min_samples",
    "min_update_samples",
)


class SettingsReader:
    """Fills a frozen dataclass from a read(name) function, field by field, under a prefix.

    Example:
        >>> values = {"calibration.frames": 10, "calibration.every": 5, "calibration.region": "roi",
        ...           "calibration.at_start": True, "calibration.pixel_samples": 3000}
        >>> SettingsReader(values.__getitem__).fill(CalibrationSettings, "calibration").frames
        10
    """

    def __init__(self, read):
        self._read = read

    def fill(self, kind, prefix):
        hints = typing.get_type_hints(kind)
        values = {}
        for field in fields(kind):
            name = f"{prefix}.{field.name}"
            values[field.name] = self._convert(name, self._read(name), hints[field.name])
        return kind(**values)

    @staticmethod
    def _convert(name, value, hint):
        if hint is bool:
            if not isinstance(value, bool):
                raise ValueError(f"parameter {name} must be true or false, got {value!r}")
            return value
        if hint in (int, float):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"parameter {name} must be a number, got {value!r}")
            if hint is int and value != int(value):
                raise ValueError(f"parameter {name} must be a whole number, got {value!r}")
            return hint(value)
        if hint is str:
            return str(value)
        return tuple(str(v) for v in value)


@dataclass(frozen=True)
class DetectorSettings:
    """Every value of the detector. Fractions are of the image height or width."""

    # image geometry
    work_width: int  # px, frames are resized to this width
    patch: int  # px, side of a patch (16 catches smaller objects than 32)
    roi_top: float  # ground ROI starts at this fraction of the height, the sky is not scored
    # self-supervision strip: ground just ahead of the wheels
    strip_top: float
    strip_x0: float
    strip_x1: float
    # soil model
    gmm_features: tuple
    gmm_k: int  # mixture components
    reg_covar: float  # added to the covariance diagonal of the standardised features
    samples_per_component: int  # fewer samples than this per component lowers gmm_k
    tau_percentile: float  # anomaly threshold: this percentile of the soil scores
    trim_frac: float  # drop the most anomalous calibration samples, refit once
    trim_min_samples: int  # trim only above this many samples
    # red gate, relative to today's soil, in robust standard deviations
    z_a: float  # patch a* above the soil median by this many
    min_sd_a: float  # Lab units, floor on the soil a* spread
    hue_margin_deg: float  # deg, patch hue at least this much redder than the soil hue
    # pixel path: catches small or far objects that a patch mean dilutes
    pix_z_a: float
    red_frac_min: float  # share of red pixels that flags a patch
    # spatial and temporal filtering
    min_cells: int  # connected flagged cells needed, unless red_frac is twice red_frac_min
    ema_alpha: float  # weight of the newest frame in the per-cell moving average
    confirm: float  # moving average that confirms a cell
    # self-supervised update from the strip
    self_update: bool
    update_every_s: float  # s between refits
    buffer_max: int  # rolling soil samples kept
    pixel_buffer_frames: int  # frames of soil pixel samples kept
    update_pixel_samples: int  # soil pixels sampled per frame
    anchor_min_frac: float  # calibration samples always make up this share of a refit
    anchor_min_samples: int  # and never fewer than this many
    guard_z_a: float  # never learn patches redder than this as soil
    min_update_samples: int  # rolling samples needed before the first refit
    # overlay for the operator
    overlay_alpha: float  # opacity of the confirmed cells

    def __post_init__(self):
        self._check_numbers()
        if not 0.0 < self.tau_percentile <= 100.0:
            raise ValueError("detector.tau_percentile must be above 0, at most 100")
        if not self.ema_alpha > 0.0:
            raise ValueError("detector.ema_alpha must be above 0")
        if not self.anchor_min_frac < 1.0:
            raise ValueError("detector.anchor_min_frac must be below 1")
        if not self.strip_x0 < self.strip_x1:
            raise ValueError("detector.strip_x0 must be left of detector.strip_x1")
        self._check_features()

    def _check_numbers(self):
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, float) and not math.isfinite(value):
                raise ValueError(f"detector.{f.name} must be finite, got {value}")
        for name in FRACTIONS:
            if not 0.0 <= getattr(self, name) <= 1.0:
                raise ValueError(f"detector.{name} must be from 0 to 1, got {getattr(self, name)}")
        for name in POSITIVE:
            if not getattr(self, name) > 0:
                raise ValueError(f"detector.{name} must be above 0, got {getattr(self, name)}")

    def _check_features(self):
        if not self.gmm_features:
            raise ValueError("detector.gmm_features must name at least one feature")
        unknown = sorted(set(self.gmm_features) - set(FEATURE_NAMES))
        if unknown:
            raise ValueError(f"detector.gmm_features {unknown} unknown, use {FEATURE_NAMES}")


@dataclass(frozen=True)
class CalibrationSettings:
    """The Recon pass: frames of safe soil the first soil model is fitted on."""

    frames: int  # frames taken
    every: int  # one frame of every this many
    region: str  # roi: the whole ground ROI, strip: the strip ahead of the wheels only
    at_start: bool  # calibrate on the first frames after start, without the service
    pixel_samples: int  # soil pixels sampled per calibration frame

    def __post_init__(self):
        for name in ("frames", "every", "pixel_samples"):
            if not getattr(self, name) > 0:
                raise ValueError(f"calibration.{name} must be above 0, got {getattr(self, name)}")
        if self.region not in CALIBRATION_REGIONS:
            raise ValueError(f"calibration.region must be one of {CALIBRATION_REGIONS}")


@dataclass(frozen=True)
class PointSettings:
    """How confirmed cells become 3D points through the depth image."""

    samples_per_side: int  # a cell gives up to this squared many points
    min_depth: float  # m, nearer readings are dropped
    max_depth: float  # m, farther readings are dropped
    depth_max_age: float  # s, largest gap between the colour and the depth stamps
    millimetres: float  # m per unit of a 16UC1 depth image (REP 118)

    def __post_init__(self):
        if not self.samples_per_side > 0:
            raise ValueError("points.samples_per_side must be above 0")
        if not 0.0 <= self.min_depth < self.max_depth:
            raise ValueError("points.min_depth must be at least 0 and below points.max_depth")
        if not self.depth_max_age >= 0.0:
            raise ValueError("points.depth_max_age must not be negative")
        if not self.millimetres > 0.0:
            raise ValueError("points.millimetres must be above 0")
