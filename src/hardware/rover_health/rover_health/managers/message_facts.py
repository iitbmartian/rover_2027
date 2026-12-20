"""From the readings messages to the facts that the rules judge. No ROS import: any object with the
fields of the message will do, which is how the tests call it."""

from rover_health.rules.computer_rules import ComputerReading


class MessageFacts:
    """Copies the fields the rules need out of a reading message. Holds no state.

    Example:
        facts = MessageFacts.computer(computer_readings_message)
    """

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
