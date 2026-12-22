"""From one decoded packet to the values of the power box reading. Plain Python, no ROS."""

from dataclasses import dataclass

INT16 = (-32768, 32767)


@dataclass(frozen=True)
class RailSettings:
    """Which packet field is the voltage of which rail, and which rail has the current sensor.

    Example:
        >>> rails = RailSettings(
        ...     ("battery",), ("battery_volts",), "battery", "battery_volts", "battery"
        ... )
        >>> rails.names
        ('battery',)
    """

    names: tuple  # rail names
    voltage_fields: tuple  # packet field of the voltage of each rail
    current_rail: str  # the rail that the current sensor measures
    current_field: str  # packet field of the sensor voltage
    battery_rail: str  # the rail whose voltage is the battery voltage

    def __post_init__(self):
        if len(self.names) != len(self.voltage_fields):
            raise ValueError("rail names and rail voltage fields must have the same length")
        if self.current_rail not in self.names:
            raise ValueError(f"current_rail '{self.current_rail}' is not in the rails")
        if self.battery_rail not in self.names:
            raise ValueError(f"battery_rail '{self.battery_rail}' is not in the rails")


@dataclass(frozen=True)
class PowerBoxValues:
    """What a packet says about the power box. A message takes `current`, `battery_voltage`,
    `temperature` and `humidity`; the rest is kept for the log and for the link statistics."""

    current: float
    battery_voltage: float
    rail_names: tuple
    rail_voltages: tuple
    rail_currents: tuple
    temperature: float
    humidity: float
    buzzer_alarm: int
    sequence: int
    uptime: int
    wifi_rssi: int
    link_loss: float


class PacketMapper:
    """Builds the power box values of a decoded packet.

    Example:
        See test_mapping.py: the current of the sensor rail is |volts - zero| / sensitivity.
    """

    def __init__(self, rails, current_sensor, current_average, battery_average):
        self._rails = rails
        self._sensor = current_sensor
        battery_field = rails.voltage_fields[rails.names.index(rails.battery_rail)]
        self._averages = {battery_field: battery_average}  # packet field: its MovingAverage
        self._averages[rails.current_field] = current_average  # a shared field takes this one

    def power_box(self, packet, link_loss):
        """The PowerBoxValues of a packet, with the loss that LinkStats measured. The sensor volts
        and the battery volts are averaged over the last packets first. The current comes from the
        averaged volts, so noise around zero_volts gives no current."""
        rails = self._rails
        nan = float("nan")
        smoothed = {field: average.take(packet[field]) for field, average in self._averages.items()}

        def value(field):
            return smoothed[field] if field in smoothed else packet[field]

        currents = tuple(
            self._sensor.amps(value(rails.current_field)) if name == rails.current_rail else nan
            for name in rails.names
        )
        voltages = tuple(value(field) for field in rails.voltage_fields)
        return PowerBoxValues(
            current=currents[rails.names.index(rails.current_rail)],
            battery_voltage=voltages[rails.names.index(rails.battery_rail)],
            rail_names=rails.names,
            rail_voltages=voltages,
            rail_currents=currents,
            temperature=packet["box_temperature"],
            humidity=packet["box_humidity"],
            buzzer_alarm=packet["buzzer_alarm"],
            sequence=packet["sequence"],  # the decoder keeps both inside uint32
            uptime=packet["uptime"],
            wifi_rssi=min(max(packet["wifi_rssi"], INT16[0]), INT16[1]),
            link_loss=link_loss,
        )
