"""Red no-go zone detector: flags ground patches that are unlike today's soil and redder than it.

Two paths flag a patch. The mean path: the patch is anomalous to the soil model, its a* is z_a
robust SDs above the soil, and its hue is redder than the soil's. The pixel path: at least
red_frac_min of its pixels are each red against the soil, which catches small or far objects.
Isolated cells are dropped unless strongly red, and a per-cell moving average must reach confirm.
Every update_every_s, unflagged cells of the strip ahead of the wheels join the soil samples.
"""

import time
from dataclasses import dataclass

import cv2
import numpy as np

from rover_perception.red_zone.detector_settings import FEATURE_NAMES
from rover_perception.red_zone.soil_features import Grid, SoilFeatures
from rover_perception.red_zone.soil_memory import SoilMemory
from rover_perception.red_zone.soil_model import SoilModel


@dataclass(frozen=True)
class Result:
    """What the detector found in one frame. Arrays are (gh, gw) over the ground ROI."""

    grid: Grid
    image_shape: tuple  # (h, w) of the work image
    score: np.ndarray  # anomaly score
    a_z: np.ndarray  # robust z-score of a* against the soil
    red_frac: np.ndarray  # share of red pixels
    mean_path: np.ndarray  # anomalous and redder than the soil, by patch means
    frac_path: np.ndarray  # enough single red pixels
    raw: np.ndarray  # after the spatial filter
    confirmed: np.ndarray  # after the temporal filter
    ms: dict  # time taken per step
    refit: bool  # the soil model was refitted on this frame

    @property
    def found(self):
        return bool(self.confirmed.any())


class NotCalibrated(RuntimeError):
    """process() was called before calibrate()."""


class RedZoneDetector:
    """Calibrate once on safe soil, then process frames in time order.

    Example:
        detector = RedZoneDetector(settings)
        detector.calibrate(soil_frames, region="roi", pixel_samples=3000)
        result = detector.process(frame, t)  # t in s
    """

    def __init__(self, settings):
        self._settings = settings
        self._features = SoilFeatures(settings)
        self._model = SoilModel(settings)
        self._memory = SoilMemory(settings, self._model)
        self._ema = None
        self._last_update_t = -np.inf

    @property
    def calibrated(self):
        return self._model.fitted

    @property
    def settings(self):
        return self._settings

    @property
    def model(self):
        return self._model

    @property
    def memory(self):
        return self._memory

    def calibrate(self, frames, region, pixel_samples):
        """Fit the soil model on BGR frames of safe soil (the Recon pass). Returns ms taken.

        region: roi uses the whole ground ROI, strip only the strip ahead of the wheels.
        """
        if not frames:
            raise ValueError("no calibration frames")
        t0 = time.perf_counter()
        X, pa, ph, pc = [], [], [], []
        rng = np.random.default_rng(0)
        for frame in frames:
            image = self._features.resize(frame)
            g = self._features.grid(image)
            if region == "roi":
                m = np.ones(g.shape, bool)
            else:
                m = self._features.strip(g, *image.shape[:2])
            X.append(g.feats[m])
            sel = np.flatnonzero(g.pixel_mask(m).ravel())
            sel = rng.choice(sel, size=min(pixel_samples, sel.size), replace=False)
            pa.append(g.pix_a.ravel()[sel])
            ph.append(g.pix_hue.ravel()[sel])
            pc.append(g.pix_C.ravel()[sel])
        self._memory.anchor(
            np.concatenate(X), (np.concatenate(pa), np.concatenate(ph), np.concatenate(pc))
        )
        self._ema = None
        self._last_update_t = -np.inf
        return (time.perf_counter() - t0) * 1000

    def process(self, frame_bgr, t):
        """Detect red zones in one BGR frame taken at time t (s)."""
        if not self.calibrated:
            raise NotCalibrated("calibrate the detector on safe soil first")
        s, colour = self._settings, self._model.colour
        ms = {}
        t0 = time.perf_counter()
        image = self._features.resize(frame_bgr)
        g = self._features.grid(image)
        gh, gw = g.shape
        ms["features"] = (time.perf_counter() - t0) * 1000

        t1 = time.perf_counter()
        score = self._model.score(g.feats.reshape(-1, len(FEATURE_NAMES))).reshape(gh, gw)
        a_z = (g.feature("a") - colour.a.median) / max(colour.a.sd, s.min_sd_a)
        redder = g.feature("hue") < colour.hue.median - s.hue_margin_deg
        mean_path = (score > self._model.tau) & (a_z > s.z_a) & redder

        pix_z = (g.pix_a - colour.pix_a.median) / max(colour.pix_a.sd, s.min_sd_a)
        red_pix = (
            (pix_z > s.pix_z_a)
            & (g.pix_hue < colour.pix_hue.median - s.hue_margin_deg)
            & (g.pix_C > colour.pix_C.median)
        )
        red_frac = SoilFeatures.block_mean(red_pix.astype(np.float32), g.patch)
        frac_path = red_frac >= s.red_frac_min
        flag = mean_path | frac_path
        raw = self._spatial(flag, red_frac)
        confirmed = self._temporal(raw)
        ms["detect"] = (time.perf_counter() - t1) * 1000

        refit = False
        if s.self_update:
            t2 = time.perf_counter()
            refit = self._learn(g, image.shape[:2], flag | confirmed, a_z, t)
            ms["update"] = (time.perf_counter() - t2) * 1000
        ms["total"] = (time.perf_counter() - t0) * 1000
        return Result(
            g, image.shape[:2], score, a_z, red_frac, mean_path, frac_path, raw, confirmed, ms,
            refit,
        )  # fmt: skip

    def _spatial(self, flag, red_frac):
        """Drop isolated cells unless strongly red."""
        s = self._settings
        n, labels, stats, _ = cv2.connectedComponentsWithStats(
            flag.astype(np.uint8), connectivity=8
        )
        keep = np.zeros(n, bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= s.min_cells
        return keep[labels] | (flag & (red_frac >= min(1.0, 2 * s.red_frac_min)))

    def _temporal(self, raw):
        """Per-cell moving average of the flags, confirmed at or above confirm."""
        s = self._settings
        if self._ema is None or self._ema.shape != raw.shape:
            self._ema = raw.astype(np.float32)
        else:
            self._ema = s.ema_alpha * raw + (1 - s.ema_alpha) * self._ema
        return self._ema >= s.confirm

    def _learn(self, g, image_shape, flagged, a_z, t):
        """Add the safe cells of the strip to the soil samples, refit when due. True on a refit."""
        s = self._settings
        safe = self._features.strip(g, *image_shape) & ~flagged & (a_z < s.guard_z_a)
        pix = None
        if safe.any():
            pm = g.pixel_mask(safe).ravel()
            sel = np.flatnonzero(pm)[:: max(1, int(pm.sum()) // s.update_pixel_samples)]
            pix = (g.pix_a.ravel()[sel], g.pix_hue.ravel()[sel], g.pix_C.ravel()[sel])
        self._memory.add(g.feats[safe], pix)
        due = t - self._last_update_t >= s.update_every_s
        if due and self._memory.rolling_samples >= s.min_update_samples:
            self._memory.refit()
            self._last_update_t = t
            return True
        return False
