"""Per-patch colour and texture features of the ground in one frame, without a loop over patches."""

from dataclasses import dataclass

import cv2
import numpy as np

from rover_perception.red_zone.detector_settings import FEATURE_NAMES


@dataclass(frozen=True)
class Grid:
    """Per-patch features of the ground ROI of one frame, in work image pixels."""

    feats: np.ndarray  # (gh, gw, len(FEATURE_NAMES))
    y0: int  # top of the ROI
    patch: int
    pix_a: np.ndarray  # per-pixel a* of the ROI, cropped to whole patches
    pix_hue: np.ndarray  # per-pixel hue angle, deg
    pix_C: np.ndarray  # per-pixel chroma

    @property
    def shape(self):
        return self.feats.shape[:2]

    def feature(self, name):
        return self.feats[..., FEATURE_NAMES.index(name)]

    def pixel_mask(self, cells):
        """The pixels of the ROI that belong to the given (gh, gw) cells."""
        return np.repeat(np.repeat(cells, self.patch, 0), self.patch, 1)


class SoilFeatures:
    """Turns a BGR frame into a Grid, and says which cells are the strip ahead of the wheels.

    Example:
        features = SoilFeatures(settings)
        image = features.resize(frame)
        grid = features.grid(image)
    """

    def __init__(self, settings):
        self._settings = settings

    def resize(self, image):
        """The frame at the work width, height in proportion."""
        width = self._settings.work_width
        h, w = image.shape[:2]
        if w == width:
            return image
        return cv2.resize(image, (width, int(round(h * width / w))), interpolation=cv2.INTER_AREA)

    @staticmethod
    def block_mean(x, p):
        gh, gw = x.shape[0] // p, x.shape[1] // p
        return x[: gh * p, : gw * p].reshape(gh, p, gw, p).mean(axis=(1, 3))

    def grid(self, image_bgr):
        """Features of the ground ROI of a work image."""
        p = self._settings.patch
        h = image_bgr.shape[0]
        y0 = int(round(self._settings.roi_top * h / p)) * p
        roi = image_bgr[y0:]
        gh, gw = roi.shape[0] // p, roi.shape[1] // p
        roi = roi[: gh * p, : gw * p]

        lab = cv2.cvtColor(roi.astype(np.float32) / 255.0, cv2.COLOR_BGR2LAB)  # true Lab units
        L, a, b = lab[..., 0], lab[..., 1], lab[..., 2]
        C = np.hypot(a, b)
        hue = np.degrees(np.arctan2(b, a))
        S = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)[..., 1].astype(np.float32) / 255.0
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.float32)
        lap = cv2.Laplacian(gray, cv2.CV_32F, ksize=3)

        mean = self.block_mean
        a_m, b_m = mean(a, p), mean(b, p)
        lap_var = np.maximum(mean(lap * lap, p) - mean(lap, p) ** 2, 0)
        feats = np.stack(
            [
                mean(L, p),
                a_m,
                b_m,
                mean(C, p),
                np.degrees(np.arctan2(b_m, a_m)),
                mean(S, p),
                np.log1p(lap_var),
            ],
            axis=-1,
        )
        return Grid(feats=feats, y0=y0, patch=p, pix_a=a, pix_hue=hue, pix_C=C)

    def strip(self, grid, image_h, image_w):
        """(gh, gw) True on the cells of the strip just ahead of the wheels."""
        s = self._settings
        gh, gw = grid.shape
        p = grid.patch
        rows = grid.y0 + np.arange(gh) * p
        cols = np.arange(gw) * p
        r_ok = rows >= s.strip_top * image_h
        c_ok = (cols >= s.strip_x0 * image_w) & (cols + p <= s.strip_x1 * image_w)
        return r_ok[:, None] & c_ok[None, :]
