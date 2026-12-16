"""Writes the text line that the power box ESP32 sends, so a test or a bench can stand in for it.

The field order, kinds and scales are those of configs/health/power_box.yaml, the file that the
decoder in rover_health reads. Plain Python, no ROS.
"""

import math
from functools import reduce


class PacketEncoder:
    """Builds `PB1,<fields>*<checksum>` from the physical values of a power box.

    Example:
        >>> encoder = PacketEncoder("PB", 1, ("sequence", "soc"), ("int", "float"), (1.0, 0.01))
        >>> encoder.line({"sequence": 7, "soc": 0.5}).decode()
        'PB1,7,50.0*0F'
    """

    def __init__(self, prefix, version, names, kinds, scales, separator=",", marker="*"):
        self._head = f"{prefix}{version}"
        self._fields = list(zip(names, kinds, scales, strict=True))
        self._separator = separator
        self._marker = marker

    def line(self, values):
        """The datagram, bytes, for `values`: field name to the number in physical units.

        A field that `values` lacks is sent as nan, which a whole-number field refuses.
        """
        body = self._separator.join(
            [self._head, *(self._text(values, *field) for field in self._fields)]
        )
        check = reduce(lambda total, byte: total ^ byte, body.encode("ascii"), 0)
        return f"{body}{self._marker}{check:02X}".encode("ascii")

    @staticmethod
    def _text(values, name, kind, scale):
        value = values.get(name, math.nan)
        if kind == "int":
            return str(int(value))
        return "nan" if math.isnan(value) else repr(value / scale)
