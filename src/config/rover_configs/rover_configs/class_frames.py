"""The frames of one class of configs/can/boards.yaml as FrameLayouts.

A field keeps the name of the message field it fills or reads (motor2.encoder). One with a `sign` is
the pair direction and pwm in its layout, and one with a `full` has the scale 1 / full.
"""

from rover_configs.model import FieldLayout, FrameLayout


class ClassFrames:
    """The FrameLayouts of one class, read from its merged layer (a Section of the loader).

    Args:
        section: the Section of the class with the defaults merged in.

    Example:
        >>> ClassFrames(section).frames()  # doctest: +SKIP
        (FrameLayout(name='motor1_sensors', ...), ...)
    """

    def __init__(self, section):
        self._section = section
        self._heartbeat = section.section("heartbeat") if "heartbeat" in section.mapping else None

    def frames(self):
        """Every FrameLayout, in file order."""
        frames = self._section.section("frames")
        return tuple(self._frame(frames.section(f), f) for f in frames)

    def _heartbeat_value(self, key):
        return None if self._heartbeat is None else self._heartbeat.value(key, str, None)

    def _frame(self, frame, name):
        fields = frame.section("fields")
        safe = frame.value("safe", list, None)
        period = frame.value("period", float, None)
        timeout = frame.value("timeout", float, None)
        if self._heartbeat is not None:
            if name == self._heartbeat_value("request"):
                period = self._heartbeat.value("period", float)
            if name == self._heartbeat_value("reply"):
                timeout = self._heartbeat.value("timeout", float, timeout)
        return FrameLayout(
            name=name,
            direction=frame.value("direction", str),
            type=frame.value("type", int),
            length=frame.value("length", int),
            fields=tuple(
                layout for key in fields for layout in self._field(fields.section(key), key)
            ),
            kind=frame.value("kind", str, None),
            safe=None if safe is None else tuple(safe),
            at_start=frame.value("at_start", bool, None),
            cancels=tuple(frame.value("cancels", list, [])),
            period=period,
            timeout=timeout,
        )

    @staticmethod
    def _field(field, name):
        offset, kind = field.value("offset", int), field.value("type", str)
        unit = field.value("unit", str, "")
        if "sign" in field.mapping:  # a direction byte and a magnitude byte
            sign = field.section("sign").value("offset", int)
            yield FieldLayout(f"{name}.direction", sign, "uint8", 1.0, "direction")
            yield FieldLayout(f"{name}.pwm", offset, kind, 1.0, unit)
            return
        scale = 1.0 / field.value("full", float) if "full" in field.mapping else None
        yield FieldLayout(
            name=name,
            offset=offset,
            type=kind,
            scale=field.value("scale", float, 1.0) if scale is None else scale,
            unit=unit,
            invalid=field.value("invalid", int, None),
            mask=field.value("mask", int, None),
        )
