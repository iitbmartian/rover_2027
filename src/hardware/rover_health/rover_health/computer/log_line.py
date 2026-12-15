"""The text of one log line about a computer. Plain Python."""

import math


class LogLine:
    """Writes the temperature, supply voltages and power flags of a ComputerSample as one line.

    Example:
        >>> from rover_health.computer.probes import ComputerSample
        >>> sample = ComputerSample(
        ...     48.0, (), (), 1500.0, 0.1, 0.2, 0.3, 9.0, None, ("EXT5V_V",), (5.1,)
        ... )
        >>> LogLine.of("pi", sample)
        'pi: cpu 48.0 C, EXT5V_V 5.10 V'
    """

    @staticmethod
    def of(name, sample):
        """The line for the computer `name`."""
        parts = [f"cpu {LogLine._number(sample.cpu_temperature, '.1f')} C"]
        parts += [
            f"{label} {LogLine._number(volts, '.2f')} V"
            for label, volts in zip(sample.voltage_names, sample.voltages, strict=True)
        ]
        flags = sample.throttle
        if flags is not None:
            words = [
                text
                for on, text in (
                    (flags.under_voltage, "under-voltage now"),
                    (flags.throttled, "throttled now"),
                    (flags.under_voltage_since_boot, "under-voltage since boot"),
                    (flags.throttled_since_boot, "throttled since boot"),
                )
                if on
            ]
            parts.append(", ".join(words) if words else "power ok")
        return f"{name}: " + ", ".join(parts)

    @staticmethod
    def _number(value, form):
        return "n/a" if math.isnan(value) else format(value, form)
