"""What today's safe soil looks like: a Gaussian mixture over standardised patch features, and
robust statistics of the soil colour that the red gates compare against."""

from dataclasses import dataclass

import numpy as np
from sklearn.mixture import GaussianMixture
from sklearn.preprocessing import StandardScaler

from rover_perception.red_zone.detector_settings import FEATURE_NAMES

# median absolute deviation times this is the standard deviation of a normal distribution
MAD_TO_SD = 1.4826


@dataclass(frozen=True)
class Spread:
    """Median and robust standard deviation of a sample."""

    median: float
    sd: float

    @classmethod
    def of(cls, x):
        median = float(np.median(x))
        sd = float(MAD_TO_SD * np.median(np.abs(x - median)))
        return cls(median, max(sd, 1e-3))


@dataclass(frozen=True)
class SoilColour:
    """The soil's colour in patch means and in single pixels."""

    a: Spread
    hue: Spread
    pix_a: Spread
    pix_hue: Spread
    pix_C: Spread
    samples: int


class SoilModel:
    """Fits the soil, scores patches against it. Unfitted until fit() is called.

    Example:
        model = SoilModel(settings)
        model.fit(patches, pixel_a, pixel_hue, pixel_chroma)
        scores = model.score(features)  # above model.tau is unlike the soil
    """

    def __init__(self, settings):
        self._settings = settings
        self._idx = [FEATURE_NAMES.index(f) for f in settings.gmm_features]
        self._scaler = None
        self._gmm = None
        self._tau = np.inf
        self._colour = None

    @property
    def fitted(self):
        return self._gmm is not None

    @property
    def tau(self):
        """Anomaly score above which a patch is unlike the soil."""
        return self._tau

    @property
    def colour(self):
        return self._colour

    def fit(self, X, pix_a, pix_hue, pix_C):
        """X: (n, len(FEATURE_NAMES)) soil patches. The worst trim_frac are dropped and the
        model refitted once, so a stray red object among them is not learned as soil."""
        s = self._settings
        Z = X[:, self._idx]
        k = int(min(s.gmm_k, max(1, len(Z) // s.samples_per_component)))
        for attempt in range(2):
            scaler = StandardScaler().fit(Z)
            Zs = scaler.transform(Z)
            gmm = GaussianMixture(
                n_components=k, covariance_type="full", reg_covar=s.reg_covar, random_state=0
            ).fit(Zs)
            scores = -gmm.score_samples(Zs)
            if attempt == 0 and s.trim_frac > 0 and len(Z) > s.trim_min_samples:
                keep = scores <= np.percentile(scores, 100 * (1 - s.trim_frac))
                Z, X = Z[keep], X[keep]
                continue
            break
        self._scaler, self._gmm = scaler, gmm
        self._tau = float(np.percentile(scores, s.tau_percentile))
        ai, hi = FEATURE_NAMES.index("a"), FEATURE_NAMES.index("hue")
        self._colour = SoilColour(
            a=Spread.of(X[:, ai]),
            hue=Spread.of(X[:, hi]),
            pix_a=Spread.of(pix_a),
            pix_hue=Spread.of(pix_hue),
            pix_C=Spread.of(pix_C),
            samples=int(len(X)),
        )

    def score(self, feats2d):
        """Anomaly score of each row of (n, len(FEATURE_NAMES)) features."""
        return -self._gmm.score_samples(self._scaler.transform(feats2d[:, self._idx]))
