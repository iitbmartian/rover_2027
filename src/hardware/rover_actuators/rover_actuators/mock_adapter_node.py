"""Adapter without a simulator: each joint is a DC motor driving an inertia with friction.

Good for tests and pipeline checks, it is not physics of the rover.
"""

import math
import random
from dataclasses import replace

from rover_msgs.msg import WheelFeedback
from rover_ros_utils.params import guard_parameters, param
from rover_ros_utils.rover_config import rover_limits
from rover_ros_utils.runner import run_node
from rover_ros_utils.topics import DRIVE_JOINTS, STEER_JOINTS

from rover_actuators.adapter import AdapterNode
from rover_actuators.motor import (
    DRIVE_MOTOR,
    DRIVE_PLANT,
    STEER_MOTOR,
    STEER_PLANT,
    JointPlant,
    motor_params,
    plant_params,
)


class MockAdapterNode(AdapterNode):
    SOURCE = WheelFeedback.SOURCE_MOCK

    def __init__(self, **node_kwargs):
        super().__init__("mock_adapter", default_rate=200.0, **node_kwargs)
        steer_motor = motor_params(self, "steer_motor", STEER_MOTOR)
        drive_motor = motor_params(self, "drive_motor", DRIVE_MOTOR)
        self.substeps = int(param(self, "substeps", 5))
        self.vel_noise = float(param(self, "vel_noise_std", 0.0))  # rad/s
        self.pos_noise = float(param(self, "pos_noise_std", 0.0))  # rad
        self.counts = int(param(self, "encoder_counts", 0))  # per wheel turn, 0 is off
        limit = float(param(self, "steer_limit", rover_limits()["steer_limit"])) + 0.1
        names = ["substeps", "vel_noise_std", "pos_noise_std", "encoder_counts", "steer_limit"]
        guard_parameters(self, names, positive=("substeps",), fixed=tuple(names))
        steer = plant_params(
            self, "steer_plant", replace(STEER_PLANT, pos_min=-limit, pos_max=limit)
        )
        drive = plant_params(self, "drive_plant", DRIVE_PLANT)
        self.plants = {j: JointPlant(steer_motor, steer) for j in STEER_JOINTS}
        self.plants.update({j: JointPlant(drive_motor, drive) for j in DRIVE_JOINTS})
        self.dt = 1.0 / self.rate
        self.create_timer(self.dt, self.step)
        self.get_logger().info("mock adapter up, motor model and no simulator")

    def _noisy(self, value, std):
        return value + random.gauss(0.0, std) if std else value

    def step(self):
        u = {j: self.duty(j, v) for j, v in self.current_effort().items()}
        self.applied = dict(u)
        h = self.dt / self.substeps
        for joint, plant in self.plants.items():
            for _ in range(self.substeps):
                plant.step(u[joint], h)
        for joint, plant in self.plants.items():
            if joint in STEER_JOINTS:
                self.pos[joint] = self._noisy(plant.pos, self.pos_noise)
                self.vel[joint] = plant.vel
                continue
            speed = self._noisy(plant.vel, self.vel_noise)
            if self.counts:
                resolution = 2 * math.pi / self.counts / self.dt  # one count per period
                speed = round(speed / resolution) * resolution
            self.vel[joint] = speed
            self.drive_pos[joint] = plant.pos
        self.mark_new(self.plants)  # every tick is a new simulated measurement
        self.publish_feedback()


def main():
    run_node(MockAdapterNode)
