"""One STM32 board as its firmware is meant to behave, without a bus or ROS.

The frames are those of class stm32 in configs/. The motors are the model of
rover_motor_model; the limit switches sit at the ends of the steering range. Like the firmware
the board sends counts, not angles: the magnet angle, the steering and drive quadrature counts, the
rate and its own clock in milliseconds modulo 64, in the two motor sensor frames.
"""

import math
import struct
from dataclasses import replace

import yaml
from rover_configs import ConfigFiles, ConfigHashes, ConfigLoader
from rover_motor_model.joint_plant import JointPlant
from rover_motor_model.motor_settings import (
    DRIVE_MOTOR,
    DRIVE_PLANT,
    STEER_MOTOR,
    STEER_PLANT,
)
from rover_node_kit.values.rover_values import RoverValues


class FakeWheelBoard:
    """Takes the frames sent to one board and gives the frames it sends. Times are seconds.
    The firmware is the same on every STM32 board: one that is no wheel gets the motors of a wheel.
    The gripper's class has no motor 2 and lists no frame of it, so that one is not sent.

    mute stops the heartbeat replies, silent every frame; reboot() restarts it.

    Example:
        board = FakeWheelBoard("fl")
        replies = board.receive(board.type_of("heartbeat"), bytes([3, 4]), now)
        board.step(0.005, now)                # moves the motors and the limit switches
        (type1, data1), (type2, data2) = board.sensors(now)    # every period of those frames
    """

    def __init__(self, wheel, initial_steer=0.0):
        config = ConfigLoader().load()
        self.wheel = wheel
        self.node_id = config.node(wheel).node_id
        self.can = config.can_class(config.node(wheel).class_name)
        self.settings = self.can.settings
        self.hash = ConfigHashes(config).all()[wheel]
        self.no_current = {  # the raw reading of each motor at 0 A
            motor: self._reading_at_rest(config.current_sensor(wheel, motor))
            for motor in ("motor1", "motor2")
        }
        self.limit_angle = RoverValues.limits()["steer_limit"]
        self.encoders = self._encoders()
        end = self.limit_angle + 0.01
        self.steer = JointPlant(STEER_MOTOR, replace(STEER_PLANT, pos_min=-end, pos_max=end))
        self.drive = JointPlant(DRIVE_MOTOR, DRIVE_PLANT)
        self.steer.pos = initial_steer
        self.silent = False
        self.mute = False
        self.limits = (False, False)  # limit1, limit2: the end of a negative and of a positive duty
        self.reboot()

    @staticmethod
    def _encoders():
        """The counts per turn of the sensors: the magnet's from rover_motors.yaml, the quadrature
        ones from configs/joints/mobility/wheels.yaml, where the node reads them."""
        wheels = ConfigFiles().path("joints/mobility/wheels.yaml").read_text(encoding="utf-8")
        found = yaml.safe_load(wheels)["wheel_joints"]["ros__parameters"]

        def counts(kind):
            return found[kind]["encoder_counts_per_motor_turn"] * found[kind]["gear_ratio"]

        return {
            "steer_mag_counts_per_rev": RoverValues.motors()["encoders"][
                "steer_mag_counts_per_rev"
            ],
            "steer_quad_counts_per_rev": counts("steer"),
            "drive_ticks_per_rev": counts("drive"),
        }

    @staticmethod
    def _reading_at_rest(sensor):
        return 0 if sensor is None else min(max(round(sensor.zero), 0), 255)

    def reboot(self):
        """Motors off, and `restarted` until restarted_hold after the next reply."""
        self.duty = (0.0, 0.0)  # drive, steer
        self.sequence = 0
        self._command_time = None
        self._first_reply = None

    def type_of(self, frame):
        """The message type of a frame of this board."""
        return self.can.frame(frame).type

    def receive(self, frame_type, data, now):
        """A frame to the board; the (type, data) frames it answers with."""
        motors, beat = self.can.frame("motors"), self.can.frame("heartbeat")
        if frame_type == motors.type and len(data) == motors.length:
            values = motors.decode(bytes(data))
            duty = (values.get("motor2.duty", 0.0), values["motor1.duty"])
            if max(map(abs, duty)) <= 1.0:
                self.duty = duty
                self.sequence = int(values["sequence"])
                self._command_time = now
        elif frame_type == beat.type and len(data) == beat.length:
            return self._reply(sum(data), now)
        return []

    def _reply(self, total, now):
        if self.silent or self.mute:
            return []
        if self._first_reply is None:
            self._first_reply = now
        frame = self.can.frame("heartbeat_reply")
        data = frame.encode(
            sum=total,
            state=self.state(now),
            protocol_version=self.settings["protocol_version"],
            config_hash=self.hash,
            last_sequence=self.sequence,
            overflows=0,
        )
        return [(frame.type, data)]

    def restarted(self, now):
        """True from a boot until restarted_hold after the first reply."""
        first = self._first_reply
        return first is None or now - first < self.settings["restarted_hold"]

    def state(self, now):
        """The state byte of a heartbeat reply."""
        left, right = self.limits
        on = {
            "restarted": self.restarted(now),
            "limit1": left,
            "limit2": right,
            "magnet_lost": False,
            "motors_timed_out": self._timed_out(now),
        }
        return sum(1 << bit for name, bit in self.settings["state_bits"].items() if on.get(name))

    def _timed_out(self, now):
        timeout = self.can.frame("motors").timeout
        return self._command_time is None or now - self._command_time > timeout

    def _blocked(self, steer):
        left, right = self.limits
        return (left and steer < 0.0) or (right and steer > 0.0)

    def step(self, dt, now):
        """Move the motors and the limit switches. The switches ride in every sensor frame."""
        drive, steer = (0.0, 0.0) if self._timed_out(now) else self.duty
        if self._blocked(steer):
            steer = 0.0
            self.steer.vel = 0.0  # the board cuts the motor at once
        self.drive.step(drive, dt)
        self.steer.step(steer, dt)
        self.limits = (self.steer.pos <= -self.limit_angle, self.steer.pos >= self.limit_angle)

    def sensors(self, now):
        """[(type, data) of motor1_sensors, (type, data) of motor2_sensors] at `now` seconds."""
        turn = 2.0 * math.pi
        steer_frame = self.can.frame("motor1_sensors")
        clock = round(now * 1000.0) % 64
        magnet_turn = self.encoders["steer_mag_counts_per_rev"]
        left, right = self.limits
        steer_counts = self.steer.pos / turn * self.encoders["steer_quad_counts_per_rev"]
        drive_counts = self.drive.pos / turn * self.encoders["drive_ticks_per_rev"]
        steer = self._sensor_frame(
            steer_frame,
            "motor1",
            board_time=clock,
            limit1=int(left),
            limit2=int(right),
            encoder=round(steer_counts) % 65536,
            magnetic_encoder=round(self.steer.pos / turn * magnet_turn) % magnet_turn,
            **{"imu.gyro_rate": self.steer.vel},
        )
        if not any(f.name == "motor2_sensors" for f in self.can.frames):
            return [(steer_frame.type, steer)]
        drive_frame = self.can.frame("motor2_sensors")
        drive = self._sensor_frame(
            drive_frame,
            "motor2",
            board_time=clock,
            limit1=0,
            limit2=0,
            encoder=round(drive_counts) % 65536,
            magnetic_encoder=None,
            **{"imu.gyro_rate": None},
        )
        return [(steer_frame.type, steer), (drive_frame.type, drive)]

    def _sensor_frame(self, frame, motor, **values):
        """The bytes of a sensor frame; the model has no motor current, so the sensor reads 0 A."""
        values["current"] = self.no_current[motor]
        return frame.encode(**{f"{motor}.{name}": v for name, v in values.items()})

    @staticmethod
    def request(first, second):
        """The data of a heartbeat request, for tests."""
        return struct.pack("<BB", first, second)
