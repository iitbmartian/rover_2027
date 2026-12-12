"""The newest JPEG of every camera, and how old it is. No rclpy."""


class LatestFrames:
    """One slot per camera. A frame older than stale_after s counts as gone, so a camera that
    dies shows as NO SIGNAL and never holds back the others."""

    def __init__(self, count, stale_after):
        self.stale_after = stale_after
        self._data = [None] * count
        self._at = [0.0] * count

    def put(self, index, data, now):
        self._data[index], self._at[index] = data, now

    def current(self, now):
        """The bytes of every camera that is fresh, None for the others."""
        return [
            data if data is not None and now - at <= self.stale_after else None
            for data, at in zip(self._data, self._at, strict=True)
        ]
