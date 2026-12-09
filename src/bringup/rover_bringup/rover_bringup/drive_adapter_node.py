"""The real rover's drive adapter in one process: drive_actuator and rover_sensors' drive_sensor,
two nodes on one executor, which costs about half the CPU and memory of a process each. The nodes,
their names, parameters and topics are those of the two executables. A crash ends both: the CAN
driver's safe frames then stop the wheels.
"""

from rover_actuators.stm32_blackpill.drive_actuator_node import DriveActuatorNode
from rover_node_kit.node.runner import NodeProcess
from rover_sensors.stm32_blackpill.drive_sensor_node import DriveSensorNode


def main():
    NodeProcess.run_all(
        [(DriveActuatorNode, DriveActuatorNode.stop_motors), (DriveSensorNode, None)],
        NodeProcess.events_executor,
    )
