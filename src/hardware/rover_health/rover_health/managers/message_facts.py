"""From the readings messages to the facts that the rules judge. No ROS import: any object with the
fields of the message will do, which is how the tests call it."""

from rover_health.rules.computer_rules import ComputerReading
from rover_health.rules.power_facts import BatteryFacts, BoxFacts


class MessageFacts:
    """Copies the fields the rules need out of a reading message. Holds no state.

    Example:
        facts = MessageFacts.battery(battery_readings_message)
    """

    @staticmethod
    def battery(message):
        """The BatteryFacts of a BatteryReadings message."""
        return BatteryFacts(
            voltage=message.voltage,
            current=message.current,
            soc=message.soc,
            cell_voltages=tuple(message.cell_voltages),
            cell_temperatures=tuple(message.cell_temperatures),
            charge_mos=message.charge_mos,
            discharge_mos=message.discharge_mos,
            bms_age=message.bms_age,
        )

    @staticmethod
    def box(message):
        """The BoxFacts of a PowerBoxReadings message."""
        return BoxFacts(
            temperature=message.temperature,
            humidity=message.humidity,
            uptime=float(message.uptime),
            buzzer_alarm=int(message.buzzer_alarm),
            wifi_rssi=int(message.wifi_rssi),
            link_loss=message.link_loss,
        )

    @staticmethod
    def computer(message):
        """The ComputerReading of a ComputerReadings message."""
        return ComputerReading(
            cpu_temperature=message.cpu_temperature,
            throttled=bool(message.throttled),
            under_voltage=bool(message.under_voltage),
            under_voltage_since_boot=bool(message.under_voltage_since_boot),
            load_1m=message.load_1m,
            memory_used=message.memory_used,
            disk_used=message.disk_used,
            uptime=message.uptime,
        )
