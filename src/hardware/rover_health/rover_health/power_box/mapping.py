"""From one decoded packet to the values of the two readings. Plain Python, no ROS."""

from dataclasses import dataclass

INT16 = (-32768, 32767)


@dataclass(frozen=True)
class RailSettings:
    """Which packet field is the voltage of which rail, and which rail has the current sensor.

    Example:
        >>> RailSettings(("battery",), ("battery_volts",), "battery", "battery_volts").names
        ('battery',)
    """

    names: tuple  # rail names, in the order of the arrays of the reading
    voltage_fields: tuple  # packet field of the voltage of each rail
    current_rail: str  # the rail that the current sensor measures
    current_field: str  # packet field of the sensor voltage

    def __post_init__(self):
        if len(self.names) != len(self.voltage_fields):
            raise ValueError("rail names and rail voltage fields must have the same length")
        if self.current_rail not in self.names:
            raise ValueError(f"current_rail '{self.current_rail}' is not in the rails")


@dataclass(frozen=True)
class BatteryValues:
    """The numbers of a BatteryReadings message."""

    voltage: float
    current: float
    soc: float
    remaining_capacity: float
    cycles: int
    cell_voltages: tuple
    cell_temperatures: tuple  # hottest first, then coldest
    charge_mos: int
    discharge_mos: int
    bms_age: float


@dataclass(frozen=True)
class PowerBoxValues:
    """The numbers of a PowerBoxReadings message."""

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
    """Builds the battery and power box values of a decoded packet.

    Example:
        See test_mapping.py: the current of the sensor rail is |volts - zero| / sensitivity.
    """

    def __init__(self, rails, current_sensor):
        self._rails = rails
        self._sensor = current_sensor

    def battery(self, packet):
        """The BatteryValues of a packet."""
        return BatteryValues(
            voltage=packet["pack_voltage"],
            current=packet["pack_current"],
            soc=packet["soc"],
            remaining_capacity=packet["remaining_capacity"],
            cycles=packet["cycles"],
            cell_voltages=packet.cell_voltages,
            cell_temperatures=(packet["bms_temperature_max"], packet["bms_temperature_min"]),
            charge_mos=packet["charge_mos"],
            discharge_mos=packet["discharge_mos"],
            bms_age=float(packet["bms_age"]),
        )

    def power_box(self, packet, link_loss):
        """The PowerBoxValues of a packet, with the loss that LinkStats measured."""
        rails = self._rails
        nan = float("nan")
        currents = tuple(
            self._sensor.amps(packet[rails.current_field]) if name == rails.current_rail else nan
            for name in rails.names
        )
        return PowerBoxValues(
            rail_names=rails.names,
            rail_voltages=tuple(packet[field] for field in rails.voltage_fields),
            rail_currents=currents,
            temperature=packet["box_temperature"],
            humidity=packet["box_humidity"],
            buzzer_alarm=packet["buzzer_alarm"],
            sequence=packet["sequence"],  # the decoder keeps both inside uint32
            uptime=packet["uptime"],
            wifi_rssi=min(max(packet["wifi_rssi"], INT16[0]), INT16[1]),
            link_loss=link_loss,
        )
