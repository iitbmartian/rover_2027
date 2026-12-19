"""The soil samples the model is fitted on: the Recon calibration (the anchor) and a rolling
buffer of the strip just ahead of the wheels, which keeps the model up with the terrain."""

from collections import deque

import numpy as np


class SoilMemory:
    """Keeps the anchor and the rolling samples, and refits the model from them.

    The anchor always makes up at least anchor_min_frac of a refit, and never fewer than
    anchor_min_samples, so a short rolling buffer cannot wipe out what Recon learned.

    Example:
        memory = SoilMemory(settings, model)
        memory.anchor(patches, (pixel_a, pixel_hue, pixel_chroma))
        memory.add(strip_patches, strip_pixels)
        memory.refit()
    """

    def __init__(self, settings, model):
        self._settings = settings
        self._model = model
        self._anchor = None
        self._anchor_pix = None
        self._rolling = deque(maxlen=settings.buffer_max)
        self._rolling_pix = deque(maxlen=settings.pixel_buffer_frames)
        self._refits = 0

    @property
    def rolling_samples(self):
        return len(self._rolling)

    @property
    def refits(self):
        return self._refits

    def anchor(self, X, pix):
        """Start over from calibration samples X and their pixels (a, hue, C)."""
        self._anchor = X
        self._anchor_pix = pix
        self._rolling.clear()
        self._rolling_pix.clear()
        self._model.fit(X, *pix)

    def add(self, X, pix):
        """Safe soil patches X and a sample of their pixels (a, hue, C), or None for no pixels."""
        self._rolling.extend(X)
        if pix is not None:
            self._rolling_pix.append(pix)

    def refit(self):
        s = self._settings
        roll = np.array(self._rolling)
        n_anchor = int(s.anchor_min_frac / (1 - s.anchor_min_frac) * len(roll))
        n_anchor = min(len(self._anchor), max(n_anchor, s.anchor_min_samples))
        rng = np.random.default_rng(self._refits)
        anc = self._anchor[rng.choice(len(self._anchor), n_anchor, replace=False)]
        X = np.concatenate([anc, roll]) if len(roll) else anc
        pix = [
            np.concatenate([self._anchor_pix[i]] + [p[i] for p in self._rolling_pix])
            for i in range(3)
        ]
        self._model.fit(X, *pix)
        self._refits += 1
