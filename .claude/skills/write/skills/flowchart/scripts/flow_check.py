"""Geometry faults of a laid out chart: what a reader would see as overlap, clipping or crossing."""

from itertools import combinations

PAGE = 880  # GitHub shows a wider image scaled down, which shrinks the labels


def rect(box):
    """left, top, right, bottom of a box."""
    return box.x - box.w / 2, box.y - box.h / 2, box.x + box.w / 2, box.y + box.h / 2


def overlap(a, b, gap=0):
    """True when two left, top, right, bottom rectangles come closer than ``gap``."""
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def segments(arrow):
    """The straight pieces of an arrow as left, top, right, bottom."""
    for (x1, y1), (x2, y2) in zip(arrow.points, arrow.points[1:]):
        if (x1, y1) != (x2, y2):
            yield min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)


def inside(a, b, slack=1):
    """True when rectangle ``a`` lies within rectangle ``b``."""
    return (a[0] >= b[0] - slack and a[1] >= b[1] - slack
            and a[2] <= b[2] + slack and a[3] <= b[3] + slack)


def crosses(a, b):
    """True when a horizontal and a vertical piece cut through each other."""
    for flat, tall in ((a, b), (b, a)):
        if flat[1] == flat[3] and tall[0] == tall[2]:
            if flat[0] < tall[0] < flat[2] and tall[1] < flat[1] < tall[3]:
                return True
    return False


class Inspector:
    """Lists the faults of one chart. An empty list means the geometry is clean.

    Example: ``Inspector(chart).faults()`` returns ``["boxes lint and unit touch"]``.
    """

    def __init__(self, chart):
        self.chart = chart

    def faults(self):
        """Every fault, as one sentence each."""
        return [*self._canvas(), *self._boxes(), *self._arrows(), *self._labels(), *self._groups()]

    def _canvas(self):
        if self.chart.width > PAGE:
            yield f"width {self.chart.width} is over {PAGE}"
        for box in self.chart.boxes.values():
            left, _, right, _ = rect(box)
            if left < 8 or right > self.chart.width - 8:
                yield f"box {box.key} leaves the canvas ({left:.0f} to {right:.0f})"

    def _groups(self):
        groups = self.chart.groups
        for group in groups:
            left, top, right, bottom = group.rect
            if left < 2 or top < 2 or right > self.chart.width - 2 or bottom > self.chart.height - 2:
                yield f"group {group.label!r} leaves the canvas"
            for key, box in self.chart.boxes.items():
                if key not in group.nodes and overlap(rect(box), group.rect):
                    yield f"box {key} lies inside group {group.label!r} but is not a member"
                if key in group.nodes and overlap(self._solid(box), group.label_box):
                    yield f"label of group {group.label!r} covers box {key}"
            for arrow in self.chart.arrows:
                if any(overlap(p, group.label_box) for p in segments(arrow)):
                    yield (f"label of group {group.label!r} covers the arrow "
                           f"{arrow.start} to {arrow.end}")
        for a, b in combinations(groups, 2):
            if overlap(a.rect, b.rect) and not (inside(a.rect, b.rect) or inside(b.rect, a.rect)):
                yield f"groups {a.label!r} and {b.label!r} cross"

    def _solid(self, box):
        """The rectangle that a box fills: half the rectangle of a diamond."""
        if box.shape == "diamond":
            return (box.x - box.w / 4, box.y - box.h / 4, box.x + box.w / 4, box.y + box.h / 4)
        return rect(box)

    def _boxes(self):
        for a, b in combinations(self.chart.boxes.values(), 2):
            if overlap(rect(a), rect(b), 10):
                yield f"boxes {a.key} and {b.key} touch"

    def _arrows(self):
        for arrow in self.chart.arrows:
            name = f"{arrow.start} to {arrow.end}"
            for key, box in self.chart.boxes.items():
                if key not in (arrow.start, arrow.end):
                    if any(overlap(piece, rect(box), 4) for piece in segments(arrow)):
                        yield f"arrow {name} runs through {key}"
            last = list(segments(arrow))[-1]
            if max(last[2] - last[0], last[3] - last[1]) < 10:
                yield f"arrow {name} ends in a piece too short for its head"
        for a, b in combinations(self.chart.arrows, 2):
            if a.start != b.start and a.end != b.end:
                if any(crosses(p, q) for p in segments(a) for q in segments(b)):
                    yield f"arrows {a.start} to {a.end} and {b.start} to {b.end} cross"

    def _labels(self):
        placed = [(a, (b[0], b[1], b[0] + b[2], b[1] + b[3]))
                  for a in self.chart.arrows if (b := a.label_box)]
        for arrow, label in placed:
            name = f"label {arrow.label!r}"
            if label[0] < 4 or label[2] > self.chart.width - 4:
                yield f"{name} leaves the canvas"
            for key, box in self.chart.boxes.items():
                # a diamond fills half of its rectangle, so its corners are free
                if overlap(label, self._solid(box)):
                    yield f"{name} covers box {key}"
            for other in self.chart.arrows:
                if other is not arrow and any(overlap(label, p) for p in segments(other)):
                    yield f"{name} covers the arrow {other.start} to {other.end}"
        for (a, one), (b, two) in combinations(placed, 2):
            if overlap(one, two, 2):
                yield f"labels {a.label!r} and {b.label!r} touch"
