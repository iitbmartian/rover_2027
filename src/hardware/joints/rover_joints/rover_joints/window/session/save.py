"""Writing what a window found: into the file, and into the running node."""

from datetime import date

RECORD_VERIFIED, RECORD_UNVERIFIED = "verified", "unverified"


class Save:
    """file: the CalibrationFile; push(values) sets {parameter name: value} on the running node and
    returns an empty string, or why it did not. `values` of write is {motor: {key: value}}; the
    filter has one set of values per wheel, under the motor None.

    A value nobody ticked stays unverified. The file is written first, so a node that is not
    running does not lose the measurement.

    Example:
        save = Save(file, push, "sensors", "rover calibrate sensors")
        message = save.write("fl", {"steer": {...}, "drive": {...}}, verified=False)
    """

    def __init__(self, file, push, block, method, today=date.today):
        self._file, self._push, self._block, self._method = file, push, block, method
        self._today = today

    def write(self, wheel, values, verified, steps=()):
        """Write the values of both motors. Returns the line to show the person."""
        record = {
            "date": self._today().isoformat(),
            "method": f"{self._method}: {', '.join(steps)}" if steps else self._method,
            "status": RECORD_VERIFIED if verified else RECORD_UNVERIFIED,
        }
        names = {}
        for motor, found in values.items():
            if not found:
                continue
            both = {**found, **record}
            self._file.write(wheel, motor, both)
            parts = (self._block, wheel, motor)
            names.update({".".join((*filter(None, parts), k)): v for k, v in both.items()})
        if not names:
            return "nothing to write"
        why = self._push(names)
        tail = "set on the running wheel_joints" if not why else f"not set on the node: {why}"
        return f"written to {self._file.path}; {tail}"
