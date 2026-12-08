"""Bench stand in for the wheel boards, rover_can and rover_actuators, to test without a rover.

drive_command -> eight simulated motors -> encoder_data_<W> at publish_rate, with what the real
chain hands over: per wheel one message for the motor frame (steering quadrature and a signed 16 bit
drive counter) and one for the sensor frame (12 bit absolute angle and a rate), stamped, and all
zeros for the first boot_delay seconds. Currents are not simulated.
"""

import math
from dataclasses import asdict, replace

from rclpy.node import Node
from rover_drive_adapter.motor.joint_plant import JointPlant
from rover_drive_adapter.motor.motor_parameters import MotorParameters
from rover_drive_adapter.motor.motor_settings import (
    DRIVE_MOTOR,
    DRIVE_PLANT,
    MOTORS,
    STEER_MOTOR,
    STEER_PLANT,
)
from rover_msgs.msg import DriveCommand, WheelEncoders
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.values.rover_values import RoverValues
from rover_node_kit.values.wheels import CAN_ORDER, WHEELS
from std_msgs.msg import Int8MultiArray

from rover_actuators.protocol import PWM_FIELD_MAX

ENCODERS = MOTORS["encoders"]
TOPICS = {  # as in rover_can config/can_topics.yaml
    "command_topic": "drive_command",
    "feedback_topic": "encoder_data_{W}",
    "sensor_check_topic": "sensor_check_{w}",
}
_PLANT_KEYS = ("inertia", "viscous", "coulomb")
PARAMETERS = {
    "pwm_max": PWM_FIELD_MAX,
    "mag_counts_per_rev": ENCODERS["steer_mag_counts_per_rev"],
    "quad_counts_per_rev": ENCODERS["steer_quad_counts_per_rev"],
    "imu_scale": ENCODERS["steer_imu_scale"],
    "ticks_per_rev": ENCODERS["drive_ticks_per_rev"],
    "initial_steer": 0.0,  # rad, every wheel
    "initial_drive_count": 1000,  # so the first real message is not all zeros
    "boot_delay": 1.0,  # s of all zero messages first
    "sim_rate": 200.0,
    "publish_rate": 20.0,
    "steer_limit": RoverValues.limits()["steer_limit"],
    **{f"mag_offset_{w}": 0.0 for w in WHEELS},
    "substeps": 5,  # motor model steps per simulation tick
    # the simulated motors and what they drive
    **{f"steer_motor.{k}": v for k, v in asdict(STEER_MOTOR).items()},
    **{f"drive_motor.{k}": v for k, v in asdict(DRIVE_MOTOR).items()},
    **{f"steer_plant.{k}": getattr(STEER_PLANT, k) for k in _PLANT_KEYS},
    **{f"drive_plant.{k}": getattr(DRIVE_PLANT, k) for k in _PLANT_KEYS},
}


class FakeWheelsNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__("elec_fake_wheels", **node_kwargs)
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
        positive = ("pwm_max", "mag_counts_per_rev", "quad_counts_per_rev", "imu_scale")
        positive += ("ticks_per_rev", "sim_rate", "publish_rate", "steer_limit", "substeps")
        NodeParameters.guard(
            self,
            list(PARAMETERS),
            signed=["initial_steer", "initial_drive_count"] + [f"mag_offset_{w}" for w in WHEELS],
            positive=positive,
            fixed=tuple(PARAMETERS),
        )
        topics = {n: self.declare_parameter(n, v).value for n, v in TOPICS.items()}
        p = {n: self.get_parameter(n).value for n in PARAMETERS}
        self.p = p
        limit = p["steer_limit"] + 0.1
        steer_motor = MotorParameters.motor(self, "steer_motor", STEER_MOTOR)
        drive_motor = MotorParameters.motor(self, "drive_motor", DRIVE_MOTOR)
        ends = replace(STEER_PLANT, pos_min=-limit, pos_max=limit)
        steer_plant = MotorParameters.plant(self, "steer_plant", ends)
        drive_plant = MotorParameters.plant(self, "drive_plant", DRIVE_PLANT)
        self.steer = {w: JointPlant(steer_motor, steer_plant) for w in WHEELS}
        self.drive = {w: JointPlant(drive_motor, drive_plant) for w in WHEELS}
        for w in WHEELS:
            self.steer[w].pos = p["initial_steer"]
        self.t_start = None
        self.u = dict.fromkeys(WHEELS, (0.0, 0.0))  # (steer, drive)
        self.dt = 1.0 / p["sim_rate"]

        def publishers(message, pattern):
            names = {w: pattern.format(w=w, W=w.upper()) for w in WHEELS}
            return {w: self.create_publisher(message, names[w], 10) for w in WHEELS}

        self.pubs = publishers(WheelEncoders, topics["feedback_topic"])
        self.checks = publishers(Int8MultiArray, topics["sensor_check_topic"])
        self.create_subscription(DriveCommand, topics["command_topic"], self.on_command, 10)
        self.create_timer(self.dt, self.simulate)
        self.create_timer(1.0 / p["publish_rate"], self.publish)
        self.get_logger().info("fake wheels up: drive_command to encoder_data_*")

    def on_command(self, msg):
        def effort(directions, pwms, i):
            if i >= len(pwms) or i >= len(directions):
                return 0.0
            return (1.0 if directions[i] else -1.0) * min(1.0, abs(pwms[i]) / self.p["pwm_max"])

        for i, w in enumerate(CAN_ORDER):
            self.u[w] = (
                effort(msg.explicit_direction, msg.explicit_pwm, i),
                effort(msg.drive_direction, msg.drive_pwm, i),
            )

    def simulate(self):
        h = self.dt / self.p["substeps"]
        for w in WHEELS:
            for _ in range(int(self.p["substeps"])):
                self.steer[w].step(self.u[w][0], h)
                self.drive[w].step(self.u[w][1], h)

    def publish(self):
        stamp = self.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        if self.t_start is None:
            self.t_start = now
        booting = now - self.t_start < self.p["boot_delay"]
        for w in WHEELS:
            for msg in self.encoder_data(w):
                if booting:
                    msg = WheelEncoders(has_motor=msg.has_motor, has_sensor=msg.has_sensor)
                msg.header.stamp = stamp.to_msg()
                self.pubs[w].publish(msg)
            self.checks[w].publish(Int8MultiArray(data=[1, 1]))

    def encoder_data(self, w):
        """(motor part, sensor part) of one wheel."""
        p = self.p
        steer, drive = self.steer[w], self.drive[w]
        per_rev = p["mag_counts_per_rev"]
        mag = int(round(steer.pos * per_rev / (2 * math.pi) + p[f"mag_offset_{w}"])) % int(per_rev)
        quad = int(round(steer.pos * p["quad_counts_per_rev"] / (2 * math.pi)))
        count = int(math.floor(drive.pos * p["ticks_per_rev"] / (2 * math.pi)))
        count = (count + p["initial_drive_count"] + 32768) % 65536 - 32768  # signed 16 bit
        rate = int(round(steer.vel / p["imu_scale"]))
        return (
            WheelEncoders(has_motor=True, steer_quad=quad, drive_quad=count),
            WheelEncoders(has_sensor=True, steer_mag=mag, steer_rate=rate),
        )


def main():
    NodeProcess.run(FakeWheelsNode)
