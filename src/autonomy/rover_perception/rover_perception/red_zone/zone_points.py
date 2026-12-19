"""3D points of the confirmed red cells, from a depth image registered to the colour image.

The points are in the camera's optical frame (x right, y down, z forward), as the depth image is,
so a costmap or any other user transforms them with TF.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole camera of the colour image: focal lengths and centre in px, and its size."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_k(cls, k, width, height):
        """From the row-major 3x3 K of a CameraInfo."""
        return cls(float(k[0]), float(k[4]), float(k[2]), float(k[5]), int(width), int(height))

    @property
    def valid(self):
        return self.fx > 0.0 and self.fy > 0.0 and self.width > 0 and self.height > 0


class ZonePoints:
    """Samples a few pixels of each confirmed cell and lifts them to 3D through the depth.

    Example:
        points = ZonePoints(settings).of(result, intrinsics, depth_m)  # (n, 3) float32, m
    """

    def __init__(self, settings):
        self._settings = settings

    def pixels(self, result, intrinsics):
        """(u, v) in colour image pixels of the samples of the confirmed cells."""
        g = result.grid
        ys, xs = np.nonzero(result.confirmed)
        if ys.size == 0:
            return np.empty(0), np.empty(0)
        n = self._settings.samples_per_side
        offsets = (np.arange(n) + 0.5) * g.patch / n  # sample centres inside a cell
        ou, ov = np.meshgrid(offsets, offsets)
        u = xs[:, None] * g.patch + ou.ravel()[None, :]
        v = g.y0 + ys[:, None] * g.patch + ov.ravel()[None, :]
        scale = intrinsics.width / result.image_shape[1]  # work image to colour image
        return u.ravel() * scale, v.ravel() * scale

    def of(self, result, intrinsics, depth_m):
        """(n, 3) float32 points of the confirmed cells; depth_m is in metres, NaN when unknown."""
        s = self._settings
        u, v = self.pixels(result, intrinsics)
        if u.size == 0:
            return np.empty((0, 3), np.float32)
        dh, dw = depth_m.shape[:2]
        # a depth image of another size covers the same view
        du = np.clip((u * dw / intrinsics.width).astype(int), 0, dw - 1)
        dv = np.clip((v * dh / intrinsics.height).astype(int), 0, dh - 1)
        z = depth_m[dv, du].astype(np.float64)
        ok = np.isfinite(z) & (z >= s.min_depth) & (z <= s.max_depth)
        z, u, v = z[ok], u[ok], v[ok]
        x = (u - intrinsics.cx) * z / intrinsics.fx
        y = (v - intrinsics.cy) * z / intrinsics.fy
        return np.stack([x, y, z], axis=1).astype(np.float32)
