"""The ROS half of rover_up.py: the brake at all times, and the bench while its screen is open."""

import threading
import time

import rclpy
from bench.bench_commands import DutyLimits, DutySchedule, SetpointBook, SetpointLimits
from bench.bench_link import BRAKE, BRAKE_REQUEST, BenchNode
from bench.command_signs import CommandSigns
from bench.wheel_book import WheelBook, WheelText
from bench.wheel_frames import WheelFrames
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rover_configs import ConfigLoader
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_node_kit.values.rover_values import RoverValues
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from params.param_client import ParamClient
from up.bench_session import BenchSession, BenchTimes
from up.drive_session import DriveSession, DriveTimes
from up.nav_side import NavSide

ANSWER_WAIT = 3.0  # s for the brake node to answer
SPINS = 10  # callbacks per round while the bench is open: about 800 messages a second come in


class RosSide:
    """Owns the ROS thread.

    Example:
        ros = RosSide(repo, wheels, max_duty=0.4)
        ros.request_brake(True)  # "brake engaged"
    """

    def __init__(self, repo, wheels, max_duty, settings, joystick):
        """settings: the target's drive settings file. joystick(): True while it drives."""
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._executor = SingleThreadedExecutor()
        self._node = rclpy.create_node("rover_up")
        self._brake = None
        for qos in (STATE_SUB, LATCHED):  # latched or live, as BrakeFollower
            self._node.create_subscription(Bool, BRAKE, self._on_brake, qos)
        self._client = self._node.create_client(SetBool, BRAKE_REQUEST)
        self._executor.add_node(self._node)

        config = ConfigLoader(repo / "configs").load()
        frames = {w: WheelFrames(config, w) for w in wheels}
        limits = RoverValues.limits()
        radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius

        def make():
            node = BenchNode(WheelBook(wheels), frames, CommandSigns.load())
            self._executor.add_node(node)
            return node

        def drop(node):
            self._executor.remove_node(node)
            node.destroy_node()

        self.bench = BenchSession(
            wheels,
            DutySchedule(DutyLimits(max_duty=max_duty)),
            SetpointBook(SetpointLimits(limits["steer_limit"], limits["max_speed"] / radius)),
            make,
            drop,
            WheelText.lines,
            BenchTimes(),
            time.monotonic,
        )

        def make_teleop():
            from rover_teleop.keyboard.keyboard_node import KeyboardNode
            from rover_teleop.launching.teleop_files import TeleopFiles

            files = TeleopFiles("keyboard").cli_args([str(settings)])
            node = KeyboardNode("teleop_dashboard", cli_args=files)
            self._executor.add_node(node)
            return node

        # the lock is shared: the callbacks of every node run in the one thread below
        self.drive = DriveSession(
            make_teleop, drop, joystick, DriveTimes(), time.monotonic, self.bench.lock
        )
        self.nav = NavSide(self._node, self.bench.lock)
        self.params = ParamClient(self._node, self.bench.lock)
        self._going = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    @property
    def node(self):
        """The rclpy node, for readers that add subscriptions: their callbacks run in this
        thread, under bench.lock."""
        return self._node

    def _on_brake(self, msg):
        self._brake = bool(msg.data)

    @property
    def brake(self):
        """What the brake node says, None when there is none."""
        return self._brake

    def _forget_dead_brake(self):
        """A latched value outlives its node: without one the brake is unknown, not engaged."""
        if self._node.count_publishers(BRAKE) == 0:
            self._brake = None
            if self.bench.open:
                self.bench.forget_brake()

    def request_brake(self, engage):
        """Ask the brake node and wait for its words; ValueError when it does not do it."""
        if not self._client.service_is_ready():
            raise ValueError("the brake node is not running")
        answered = threading.Event()
        with self.bench.lock:
            future = self._client.call_async(SetBool.Request(data=engage))
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(ANSWER_WAIT):
            raise ValueError(f"the brake node did not answer within {ANSWER_WAIT:g} s")
        reply = future.result()
        if not reply.success:
            raise ValueError(reply.message or "the brake node refused")
        return reply.message or ("brake engaged" if engage else "brake released")

    def _loop(self):
        next_look = 0.0
        while self._going:
            with self.bench.lock:
                for _ in range(SPINS if self.bench.open else 3):
                    self._executor.spin_once(timeout_sec=0.0)
                now = time.monotonic()
                if now >= next_look:
                    next_look = now + 0.5
                    self._forget_dead_brake()
                self.bench.tick(now)
                self.drive.tick(now)
            time.sleep(0.005)

    def close(self):
        self._going = False
        self._thread.join(2.0)
        self.drive.shut()
        self.bench.shut()
        self._node.destroy_node()
        rclpy.try_shutdown()
