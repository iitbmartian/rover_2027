"""The wheel names and their one canonical order. Every package takes them from here."""

WHEELS = ("fl", "fr", "bl", "br")  # front left, front right, back left, back right
CAN_ORDER = ("fr", "fl", "br", "bl")  # the order of the CAN node ids and of drive_command


def check_order(order, name="the wheel order"):
    """The wheel names of `order` in lower case, or a ValueError unless each wheel is there once."""
    order = [str(w).lower() for w in order]
    if sorted(order) != sorted(WHEELS):
        raise ValueError(f"{name} must list {', '.join(WHEELS)} once each, got {order}")
    return order


def to_canonical(values, order):
    """`values` given in the wheel order `order`, as a dict by wheel name in the order of WHEELS."""
    order = check_order(order)
    if len(values) != len(order):
        raise ValueError(f"{len(values)} values for {len(order)} wheels")
    by_wheel = dict(zip(order, values, strict=True))
    return {w: by_wheel[w] for w in WHEELS}


def from_canonical(by_wheel, order):
    """The values of a dict by wheel name as a list in the wheel order `order`."""
    return [by_wheel[w] for w in check_order(order)]
