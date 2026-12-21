"""Where a saved parameter file goes after the laptop: over the primary computer, else straight to
the Pi."""


class KeepRoute:
    """keep(path, before, after) for LiveParams: `first` over the primary (None: none set), else
    `fallback` straight to the Pi. Each returns a problem in words, "" when stored.

    Example:
        KeepRoute(file_send.store, pi_link.store, print).store("configs/a.yaml", old, new)
    """

    def __init__(self, first, fallback, say):
        self._first, self._fallback, self._say = first, fallback, say

    def store(self, path, before, after) -> str:
        if self._first is None:
            return self._fallback(path, before, after)
        problem = self._first(path, before, after)
        if not problem:
            self._say(f"{path} went over the NUC")
            return ""
        self._say(f"{path} not over the NUC ({problem}): straight to the Pi")
        return self._fallback(path, before, after)
