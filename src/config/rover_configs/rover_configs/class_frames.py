"""The frames of one class of configs/can/boards.yaml as the FrameLayouts the wheel firmware reads.

boards.yaml names a frame field by the message field it fills (motor2.velocity). The wheel firmware
still uses its own names (drive_velocity), and a field with a `sign` or a `full` is the pair
direction and pwm, or a scale, in its layouts. The table below maps one to the other.
"""

from rover_configs.model import FieldLayout, FrameLayout

# class -> frame -> message field -> the name the firmware gives it
LEGACY_NAMES = {
    "wheel": {
        "motor1_sensors": {
            "motor1.board_time": "board_time",
            "motor1.limit1": "limit1",
            "motor1.limit2": "limit2",
            "motor1.current": "current",
            "motor1.encoder": "encoder",
            "motor1.magnet": "magnet",
            "motor1.rate": "rate",
        },
        "motor2_sensors": {
            "motor2.board_time": "board_time",
            "motor2.limit1": "limit1",
            "motor2.limit2": "limit2",
            "motor2.current": "current",
            "motor2.encoder": "encoder",
            "motor2.magnet": "magnet",
            "motor2.rate": "rate",
        },
        "motors": {"motor2.duty": "drive", "motor1.duty": "steer"},
    },
    "wrist": {
        "feedback": {
            "motor1.angle": "quad_1",
            "motor2.angle": "quad_2",
            "motor1.current": "acs_1",
            "motor2.current": "acs_2",
        },
        "motors": {"motor1.duty": "vel_l", "motor2.duty": "vel_r"},
    },
    "base": {
        "feedback": {
            "motor1.angle": "quad_1",
            "motor2.angle": "quad_2",
            "motor1.current": "current",
        },
        "limit": {"motor1.limit1": "left", "motor2.limit2": "right"},
        "motors": {"motor1.duty": "velocity", "motor2.duty": "velocity_2"},
    },
}


class ClassFrames:
    """The FrameLayouts of one class, read from its merged layer (a Section of the loader).

    Args:
        name: the class name.
        section: the Section of the class with the defaults merged in.

    Example:
        >>> ClassFrames("wheel", section).frames()  # doctest: +SKIP
        (FrameLayout(name='sensors', ...), ...)
    """

    def __init__(self, name, section):
        self._name = name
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
        names = LEGACY_NAMES.get(self._name, {}).get(name, {})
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
                layout
                for key in fields
                for layout in self._field(fields.section(key), names.get(key, key))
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
