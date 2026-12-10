"""A flag that needs its condition for on_time to rise and its absence for off_time to drop."""


class Debounce:
    """Example:
    >>> flag = Debounce()
    >>> flag(True, 0.1, on_time=0.1, off_time=0.4)
    True
    """

    def __init__(self):
        self.on, self.t_true, self.t_false = False, 0.0, 0.0

    def __call__(self, cond, dt, on_time, off_time):
        if cond:
            self.t_true += dt
            self.t_false = 0.0
            if self.t_true >= on_time:
                self.on = True
        else:
            self.t_false += dt
            self.t_true = 0.0
            if self.t_false >= off_time:
                self.on = False
        return self.on
