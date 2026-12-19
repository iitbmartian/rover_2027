"""Where the output of a gear train sits inside its play, from the encoder on the motor side."""


class PlayBand:
    """How far the output is ahead of the motor's encoder, always 0 to `width` counts.

    The two are lined up with the gears pressed one way: 0 is the motor pushing forward, `width`
    the motor pushing backward. So the play is an error to one side only, and no turn around has to
    be looked for. The gears are known to be pressed once the motor has turned further than the
    play; until then the band is not aligned.

    Example:
        >>> band = PlayBand(100.0)
        >>> [band.update(count) for count in (0, 200, 170, 50)]
        [0.0, 0.0, 30.0, 100.0]
    """

    def __init__(self, width):
        self._width = width
        self.clear()

    def clear(self):
        """Forget where the output sits, after the encoder lost counts."""
        self._offset = None  # None: not aligned
        self._last = self._lowest = self._highest = None

    @property
    def aligned(self):
        """The place of the output is known. Without play it always is."""
        return self._width == 0.0 or self._offset is not None

    @property
    def touching(self):
        """The gears are pressed, so the output moves with the encoder."""
        return self._width == 0.0 or self._offset in (0.0, self._width)

    def update(self, count):
        """Take a continuous encoder count; the counts the output is ahead, 0 until aligned."""
        if self._width == 0.0:
            return 0.0
        if self._offset is None:
            self._line_up(count)
        else:  # the output stands still while the motor crosses the play
            self._offset = min(max(self._offset + self._last - count, 0.0), self._width)
        self._last = count
        return self._offset or 0.0

    def _line_up(self, count):
        if self._last is None:
            self._lowest = self._highest = count
        self._lowest = min(self._lowest, count)
        self._highest = max(self._highest, count)
        if count - self._lowest >= self._width:
            self._offset = 0.0
        elif self._highest - count >= self._width:
            self._offset = self._width
