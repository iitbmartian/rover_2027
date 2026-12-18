"""Wheel board emulator without a simulator: each joint is a DC motor driving an inertia.

The board commands (hw/<w>/command) are the motor duties, and the joints come out as the boards'
states (hw/<w>/state) and health. Good for tests and pipeline checks, it is not physics of the
rover.
ros2 launch rover_fakes mock.launch.py starts it with the drive stack.
"""

import math
import random
from dataclasses import replace

from rover_drive_adapter_kit.emulation.wheel_board_emulator import WheelBoardEmulator
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_parameters import MotorParameters
from rover_motor_model.motor_settings import (
    DRIVE_MOTOR,
    DRIVE_PLANT,
    STEER_MOTOR,
    STEER_PLANT,
)
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.rover_values import RoverValues

MAX_STEP = 0.5  # s: after a longer stall the motors do not jump ahead


class MockAdapterNode(WheelBoardEmulator):
    """The node `mock_adapter`: eight simulated motors behind the wheel boards' topics.

    NodeProcess.run(MockAdapterNode)
    """

    SETTINGS_FILE = "config/mock_drive.yaml of rover_fakes"
    INGESTS_JOINT_STATES = False  # the plants are the joints

    def __init__(self, **node_kwargs):
        super().__init__("mock_adapter", **node_kwargs)
        steer_motor = MotorParameters.motor(self, "steer_motor", STEER_MOTOR)
        drive_motor = MotorParameters.motor(self, "drive_motor", DRIVE_MOTOR)
        self.substeps = int(NodeParameters.read(self, "substeps", 5))
        self.vel_noise = float(NodeParameters.read(self, "vel_noise_std", 0.0))  # rad/s
        self.pos_noise = float(NodeParameters.read(self, "pos_noise_std", 0.0))  # rad
        self.counts = int(
            NodeParameters.read(self, "encoder_counts", 0)
        )  # per wheel turn, 0 is off
        limit = (
            float(NodeParameters.read(self, "steer_limit", RoverValues.limits()["steer_limit"]))
            + 0.1
        )
        names = ["substeps", "vel_noise_std", "pos_noise_std", "encoder_counts", "steer_limit"]
        NodeParameters.guard(self, names, positive=("substeps",), fixed=tuple(names))
        steer = MotorParameters.plant(
            self, "steer_plant", replace(STEER_PLANT, pos_min=-limit, pos_max=limit)
        )
        drive = MotorParameters.plant(self, "drive_plant", DRIVE_PLANT)
        self.plants = {j: JointPlant(steer_motor, steer) for j in STEER_JOINTS}
        self.plants.update({j: JointPlant(drive_motor, drive) for j in DRIVE_JOINTS})
        self.dt = 1.0 / self.rate
        self._stepped = None  # node clock time of the last step
        self.create_timer(self.dt, self.step)
        self.get_logger().info("mock adapter up, motor model and no simulator")

    def _noisy(self, value, std):
        return value + random.gauss(0.0, std) if std else value

    def step(self):
        u = self.duties()
        dt = self._passed()
        substeps = max(1, math.ceil(dt * self.substeps / self.dt - 1e-9))
        h = dt / substeps
        turned = {j: plant.pos for j, plant in self.plants.items()}
        for joint, plant in self.plants.items():
            for _ in range(substeps):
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
            # the angle the board's quadrature counts, with the noise of the speed in it
            moved = plant.pos - turned[joint] + (speed - plant.vel) * dt
            self.drive_pos[joint] = self.drive_pos.get(joint, 0.0) + moved
        now = self.get_clock().now()
        self.src_time = dict.fromkeys(self.plants, now)
        self.mark_new(self.plants)  # every tick is a new simulated measurement
        self.publish_states()

    def _passed(self):
        """s since the last step. The boards' counts are read against the clock, so a late step
        has to move them as far as the time that passed."""
        now = self.get_clock().now()
        last, self._stepped = self._stepped, now
        if last is None:
            return self.dt
        return min(max((now - last).nanoseconds * 1e-9, 0.0), MAX_STEP)


def main():
    """ros2 run rover_fakes mock_adapter"""
    NodeProcess.run(MockAdapterNode)
