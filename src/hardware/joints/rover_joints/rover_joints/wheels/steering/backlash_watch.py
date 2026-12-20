"""Whether a gear train is inside its play, from the counts of the encoder on the motor side."""


class BacklashWatch:
    """After the motor turns around, the output stands still until the play is taken up.

    width: the play in encoder counts, 0 for none. reversal: counts back that are a turn around
    and not noise.

    Example:
        watch = BacklashWatch(100.0)
        watch.update(count)  # True while the output may not be moving with the motor
    """

    def __init__(self, width, reversal=4.0):
        self.width = width
        self._reversal = reversal
        self._direction = 0
        self._peak = self._turned_at = None
        self._taken_up = False

    def update(self, count):
        if self._peak is None:
            self._peak = self._turned_at = count
        if self._direction == 0:
            if abs(count - self._turned_at) >= max(self._reversal, self.width):
                self._direction = 1 if count > self._turned_at else -1
                self._peak, self._taken_up = count, True
        elif (count - self._peak) * self._direction > 0:
            self._peak = count
        elif (self._peak - count) * self._direction >= self._reversal:
            self._direction = -self._direction
            self._turned_at, self._peak, self._taken_up = self._peak, count, False
        if self._direction and not self._taken_up:
            self._taken_up = (count - self._turned_at) * self._direction >= self.width
        return self.width > 0 and not self._taken_up
