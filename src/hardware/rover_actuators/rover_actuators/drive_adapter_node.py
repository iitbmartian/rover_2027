"""The real rover's drive adapter in one process: drive_actuator and rover_sensors' drive_sensor,
two nodes on one executor, which costs about half the CPU and memory of a process each. The nodes,
their names, parameters and topics are those of the two executables. A crash ends both: the CAN
driver's safe frames then stop the wheels.
"""

from rover_ros_utils.runner import events_executor, run_nodes
from rover_sensors.drive_sensor_node import DriveSensorNode

from rover_actuators.drive_actuator_node import DriveActuatorNode


def main():
    run_nodes(
        [(DriveActuatorNode, DriveActuatorNode.stop_motors), (DriveSensorNode, None)],
        events_executor,
    )
