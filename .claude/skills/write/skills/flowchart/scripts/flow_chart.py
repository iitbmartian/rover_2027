"""The model and layout of one diagram: boxes on a grid, arrows between them and groups around them."""

from dataclasses import dataclass

TITLE_SIZE, QUESTION_SIZE, NOTE_SIZE, LABEL_SIZE = 16, 14, 12, 13
TITLE_LINE, QUESTION_LINE, NOTE_LINE, NOTE_GAP = 21, 18, 16, 3
PAD_X, PAD_Y, ICON = 14, 12, 24
MARGIN, ROW_GAP, STUB = 20, 34, 18
GROUP_PAD, GROUP_LABEL, GROUP_NOTE = 18, 20, 16
GROUP_COLOURS = ("orange", "violet", "cyan")  # by nesting depth, when a group names no colour
# advance widths of Arial in thousandths of the font size
NARROW = {**dict.fromkeys("ijl", 222), **dict.fromkeys(" .,:;!/\\[]ft", 278),
          **dict.fromkeys("r()-`{}", 333), **dict.fromkeys("'|", 240), '"': 355}
WIDE = {**dict.fromkeys("mM", 850), **dict.fromkeys("wW", 830), **dict.fromkeys("@%", 920),
        **dict.fromkeys("ABEKPSVXY&", 667), **dict.fromkeys("CDHNRU", 722),
        **dict.fromkeys("GOQ", 778), **dict.fromkeys("FTZ", 611),
        **dict.fromkeys("ckszvxyJ", 500), "I": 278, "L": 556}


def text_width(text, size, bold=False):
    """Width in pixels of one line, with a margin for wider system fonts."""
    units = sum(NARROW.get(c, WIDE.get(c, 556)) for c in text)
    return units * size / 1000 * (1.08 if bold else 1.03)


@dataclass
class Box:
    """One node: its words, kind and place. ``x`` and ``y`` are its centre after layout.

    Example: ``Box("lint", "check", ["1 lint"], [], col=0, row=1).size("cut")`` sets ``w`` and ``h``.
    """

    key: str
    kind: str
    title: list
    note: list
    col: float
    row: float
    width: float = 0
    icon: bool = False
    shape: str = "box"
    skew: float = 0  # horizontal slant of a parallelogram
    x: float = 0
    y: float = 0
    w: float = 0
    h: float = 0
    row_top: float = 0  # upper edge of the tallest box of its row

    @property
    def title_size(self):
        """Font size of the title: smaller inside a diamond."""
        return QUESTION_SIZE if self.shape == "diamond" else TITLE_SIZE

    @property
    def title_line(self):
        """Line height of the title."""
        return QUESTION_LINE if self.shape == "diamond" else TITLE_LINE

    def text_size(self):
        """Width and height of the words."""
        widths = [text_width(t, self.title_size, True) for t in self.title]
        widths += [text_width(t, NOTE_SIZE) for t in self.note]
        high = len(self.title) * self.title_line + len(self.note) * NOTE_LINE
        return max(widths), high + (NOTE_GAP if self.note else 0)

    def size(self):
        """Fit the box to its words, or keep the given width."""
        shape = self.shape
        wide, high = self.text_size()
        wide += ICON if self.icon else 0
        if shape == "diamond":
            # a rectangle fits inside a diamond when wide/w + high/h <= 1
            self.h = max(high * 2.1, 64)
            self.w = max(self.width, wide / (1 - high / self.h) + 12)
        else:
            self.h = high + 2 * PAD_Y
            self.skew = self.h / 3 if shape == "slant" else 0
            self.w = max(self.width, wide + 2 * PAD_X + self.skew
                         + (10 if shape in ("pill", "bar") else 0))

    def side(self, name):
        """The point where an arrow leaves or enters: top, bottom, left or right."""
        inset = self.skew / 2  # the slanted sides of a parallelogram lean inwards at mid height
        return {"top": (self.x, self.y - self.h / 2), "bottom": (self.x, self.y + self.h / 2),
                "left": (self.x - self.w / 2 + inset, self.y),
                "right": (self.x + self.w / 2 - inset, self.y)}[name]


@dataclass
class Arrow:
    """One edge. ``route`` names its path, ``style`` its look: main, loop or exception.

    ``points`` holds the path after layout. ``offset`` moves a lane further out, so that two
    nested loops use different lanes.

    Example: ``Arrow("lint", "unit", label="packages", route="fan").label`` is ``"packages"``.
    """

    start: str
    end: str
    label: str = ""
    route: str = "auto"
    style: str = ""
    offset: float = 0
    points: tuple = ()
    label_box: tuple = ()  # left, top, width, height

    def lay(self, a, b):
        """Compute the path from box ``a`` to box ``b``."""
        route = self.route
        if route == "auto":
            route = "down" if abs(a.x - b.x) < 1 else "across" if abs(a.y - b.y) < 1 else "fan"
        if route == "down":
            self.points = (a.side("bottom"), b.side("top"))
        elif route == "across":
            sides = ("right", "left") if a.x < b.x else ("left", "right")
            self.points = (a.side(sides[0]), b.side(sides[1]))
        elif route in ("fan", "join"):
            # down, across, down; a labelled arrow turns higher to leave room for its words
            (sx, sy), (ex, ey) = a.side("bottom"), b.side("top")
            turn = min(ey, b.row_top) - (STUB * 2 if self.label else STUB)
            self.points = ((sx, sy), (sx, turn), (ex, turn), (ex, ey))
        elif route == "lane":
            (sx, sy), (ex, ey) = a.side("right"), b.side("right")
            lane = max(sx, ex) + STUB + self.offset
            self.points = ((sx, sy), (lane, sy), (lane, ey), (ex, ey))
        elif route == "lane-left":
            (sx, sy), (ex, ey) = a.side("left"), b.side("left")
            lane = min(sx, ex) - STUB - self.offset
            self.points = ((sx, sy), (lane, sy), (lane, ey), (ex, ey))
        elif route == "up-side":
            sx, sy = a.side("top")
            ex, ey = b.side("right" if a.x > b.x else "left")
            self.points = ((sx, sy), (sx, ey), (ex, ey))
        elif route == "side-down":
            sx, sy = a.side("right" if b.x > a.x else "left")
            self.points = ((sx, sy), (b.x, sy), b.side("top"))
        elif route == "down-side":
            sx, sy = a.side("bottom")
            ex, ey = b.side("left" if b.x > a.x else "right")
            self.points = ((sx, sy), (sx, ey), (ex, ey))
        elif route == "tree":
            (sx, sy), (ex, ey) = a.side("right"), b.side("left")
            self.points = ((sx, sy), (sx + STUB, sy), (sx + STUB, ey), (ex, ey))
        else:
            raise ValueError(f"unknown route {route!r} of {self.start} to {self.end}")

    def pick_style(self, a, b):
        """Keep the given style, else choose: exception to a failure, loop upwards (a tree branch is no loop), otherwise main."""
        if self.style:
            return
        if {a.kind, b.kind} & {"fail", "exception"}:
            self.style = "exception"
        elif self.route != "tree" and self.points[-1][1] < self.points[0][1] - 1:
            self.style = "loop"
        else:
            self.style = "main"

    def place_label(self):
        """Put the label beside the segment that belongs to this arrow alone."""
        if not self.label:
            return
        wide, high = text_width(self.label, LABEL_SIZE, True) + 8, 18
        points = self.points
        if len(points) == 4 and self.route == "tree":
            (x1, y), (x2, _) = points[2], points[3]
            self.label_box = ((x1 + x2 - wide) / 2, y - high - 2, wide, high)
        elif len(points) == 4 and not self.route.startswith("lane"):  # fan: beside the last vertical piece
            (x, y1), (_, y2) = points[2], points[3]
            self.label_box = (x + 4, (y1 + y2 - high) / 2 - 1, wide, high)
        elif points[0][0] == points[1][0]:  # leaves downwards
            x, y = points[0]
            self.label_box = (x + 5, y + 3, wide, high)
        else:  # leaves sideways: above the line, near its start
            x, y = points[0]
            left = x + 5 if points[1][0] > x else x - wide - 5
            self.label_box = (left, y - high - 1, wide, high)


@dataclass
class Group:
    """A dashed block around related boxes: its words, members and place after layout.

    Example: ``Group("Drive Loop", "10 Hz", ["drive", "check"]).label`` is ``"Drive Loop"``.
    """

    label: str
    note: str
    nodes: list
    colour: str = ""
    depth: int = 0  # how many groups enclose this one
    rect: tuple = ()  # left, top, right, bottom
    label_box: tuple = ()  # left, top, right, bottom of the words in the top left corner

    def enclose(self, items):
        """Wrap the rectangles of the items, with padding and room for the words above."""
        left = min(i[0] for i in items) - GROUP_PAD
        right = max(i[2] for i in items) + GROUP_PAD
        top = min(i[1] for i in items) - GROUP_PAD - GROUP_LABEL - (GROUP_NOTE if self.note else 0)
        bottom = max(i[3] for i in items) + GROUP_PAD
        self.rect = (left, top, right, bottom)
        wide = max(text_width(self.label, LABEL_SIZE, True), text_width(self.note, NOTE_SIZE))
        words = GROUP_LABEL + (GROUP_NOTE if self.note else 0)
        self.label_box = (left + 16, top + 4, left + 16 + wide, top + words)


class Chart:
    """A whole diagram read from its YAML source, laid out on construction.

    Example: ``Chart(yaml.safe_load(text), palette).height`` is the canvas height in pixels.
    """

    def __init__(self, data, palette):
        self.title = data["title"]
        self.description = data["description"]
        self.width = data["width"]
        self.columns = data["columns"]
        self.kinds = palette["kinds"]
        self.boxes = {key: self._box(key, spec) for key, spec in data["nodes"].items()}
        self.arrows = [Arrow(**{"start": e.pop("from"), "end": e.pop("to"), **e})
                       for e in (dict(e) for e in data.get("edges", []))]
        self.groups = [Group(g["label"], g.get("note", ""), list(g["nodes"]), g.get("colour", ""))
                       for g in data.get("groups", [])]
        self.bottom = self._place_rows(data.get("gaps", {}), data.get("gap", ROW_GAP))
        for arrow in self.arrows:
            a, b = self.boxes[arrow.start], self.boxes[arrow.end]
            arrow.lay(a, b)
            arrow.pick_style(a, b)
            arrow.place_label()
        self._place_groups()
        self.height = round(self.bottom + MARGIN)

    def _box(self, key, spec):
        kind = self.kinds[spec["kind"]]
        note = spec.get("note", "")
        box = Box(key, spec["kind"], str(spec["text"]).split("\n"),
                  str(note).split("\n") if note else [], spec.get("col", 0), spec["row"],
                  spec.get("width", 0), "icon" in kind, kind["shape"])
        box.size()
        return box

    def _x(self, col):
        """Pixel centre of a column index. A half index lies between two columns."""
        low = int(col)
        if col == low:
            return self.columns[low]
        return self.columns[low] + (self.columns[low + 1] - self.columns[low]) * (col - low)

    def _place_rows(self, gaps, gap):
        """Set every centre and return the lowest edge. A half row lies between two rows."""
        top, centres, tops = MARGIN, {}, {}
        whole = [b for b in self.boxes.values() if b.row == int(b.row)]
        for row in sorted({b.row for b in whole}):
            top += gaps.get(row, gap) if centres else 0
            in_row = [b for b in whole if b.row == row]
            self._level([b for b in in_row if self.kinds[b.kind]["shape"] != "diamond"])
            high = max(b.h for b in in_row)
            centres[row], tops[row] = top + high / 2, top
            top += high
        for box in self.boxes.values():
            low = int(box.row)
            box.x, box.y, box.row_top = self._x(box.col), centres[low], tops[low]
            if box.row != low:
                box.y += (centres[low + 1] - centres[low]) * (box.row - low)
        return max(b.y + b.h / 2 for b in self.boxes.values())

    def _place_groups(self):
        """Fit every group around its boxes, inner arrows and nested groups, innermost first."""
        for group in self.groups:
            group.depth = sum(set(group.nodes) < set(g.nodes) for g in self.groups)
            group.colour = group.colour or GROUP_COLOURS[min(group.depth, len(GROUP_COLOURS) - 1)]
        for group in sorted(self.groups, key=lambda g: len(g.nodes)):
            members = set(group.nodes)
            items = [self._outline(self.boxes[k]) for k in group.nodes]
            for arrow in self.arrows:
                if {arrow.start, arrow.end} <= members:
                    items += [(x, y, x, y) for x, y in arrow.points]
                if arrow.start in members and arrow.label_box:
                    left, top, wide, high = arrow.label_box
                    items.append((left, top, left + wide, top + high))
            items += [g.rect for g in self.groups if g.rect and set(g.nodes) < members]
            group.enclose(items)
        self.groups.sort(key=lambda g: g.depth)
        self.bottom = max([self.bottom, *(g.rect[3] for g in self.groups)])

    @staticmethod
    def _outline(box):
        return box.x - box.w / 2, box.y - box.h / 2, box.x + box.w / 2, box.y + box.h / 2

    @staticmethod
    def _level(boxes):
        """Give the boxes of one row the same height."""
        for box in boxes:
            box.h = max(b.h for b in boxes)
