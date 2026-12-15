"""Topic, service and action names with `*` for one name segment.

A contract lists `can/*/tx` once instead of one entry per board. `*` stands for any one segment
and never spans a `/`. It is allowed as a whole segment (`can/*/tx`) or at the start or end of a
segment (`can_bus_*/set_boards`, `*_actuator`).
"""

from dataclasses import dataclass


def _segments(name):
    return name.lstrip("/").split("/")


def _split(segment):
    """(prefix, suffix) of a segment with a `*`, None for an exact segment."""
    if "*" not in segment:
        return None
    prefix, _, suffix = segment.partition("*")
    return prefix, suffix


def _segment_matches(pattern, segment):
    parts = _split(pattern)
    if parts is None:
        return pattern == segment
    prefix, suffix = parts
    return (
        len(segment) > len(prefix) + len(suffix)
        and segment.startswith(prefix)
        and segment.endswith(suffix)
    )


def _segments_could_match(a, b):
    pa, pb = _split(a), _split(b)
    if pa is None:
        return _segment_matches(b, a)
    if pb is None:
        return _segment_matches(a, b)
    (prefix_a, suffix_a), (prefix_b, suffix_b) = pa, pb
    near = prefix_a.startswith(prefix_b) or prefix_b.startswith(prefix_a)
    far = suffix_a.endswith(suffix_b) or suffix_b.endswith(suffix_a)
    return near and far


@dataclass(frozen=True)
class NamePattern:
    """A name that may hold `*`, as written in a contract.

    Example:
        pattern = NamePattern("can/*/tx")
        pattern.matches("can/fr/tx")  # True
        pattern.matches("can/fr/extra/tx")  # False, `*` is one segment
        NamePattern.could_match("can/*/tx", "can/fr/tx")  # True
        NamePattern.could_match("can/*/tx", "can/fr/rx")  # False
        NamePattern("a*b").problem()  # "* sits in the middle of the segment a*b"
    """

    text: str

    @staticmethod
    def is_pattern(name):
        return "*" in name

    def problem(self):
        """Why the `*` is misplaced, None when the name is fine (an exact name is fine)."""
        segments = _segments(self.text)
        if not self.is_pattern(self.text):
            return None
        if segments == ["*"]:
            return "the whole name is *, name at least one more segment"
        for segment in segments:
            if segment.count("*") > 1:
                return f"more than one * in the segment {segment}"
            if segment != "*" and "*" in segment[1:-1]:
                return f"* sits in the middle of the segment {segment}"
        return None

    def matches(self, name):
        """Does the exact name fit the pattern."""
        mine, theirs = _segments(self.text), _segments(name)
        return len(mine) == len(theirs) and all(
            _segment_matches(p, s) for p, s in zip(mine, theirs, strict=True)
        )

    @staticmethod
    def could_match(a, b):
        """Could two names, each exact or a pattern, name the same thing."""
        left, right = _segments(a), _segments(b)
        return len(left) == len(right) and all(
            _segments_could_match(x, y) for x, y in zip(left, right, strict=True)
        )
