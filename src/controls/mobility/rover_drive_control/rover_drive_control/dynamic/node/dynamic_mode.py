"""control_mode dynamic in wheel_controller: the parts of dynamic/ built from their settings, their
inputs (IMU, measured currents) and their outputs (mobility/guard, mobility/slip, mobility/slope).

Only the running state uses them; braking holds the wheels with the plain loops. The IMU is taken
in base_link axes, through the fixed transform from its frame, looked up at its first sample.
"""

from dataclasses import replace

from rclpy.time import Time
from rover_drive_joints.joint_names import JOINTS
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_msgs.msg import DriveGuard, DriveSlip, SlopeEstimate, WheelFeedback
from rover_node_kit.node.topic_names import WHEEL_FEEDBACK
from rover_node_kit.values.rover_values import RoverValues
from rover_node_kit.values.wheels import WHEELS
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener

from rover_drive_control.dynamic.dynamic_loops import DynamicLoops
from rover_drive_control.dynamic.load.disturbance_observer import DisturbanceObserver
from rover_drive_control.dynamic.node.dynamic_reports import DynamicReports
from rover_drive_control.dynamic.node.imu_frame import ImuFrame
from rover_drive_control.dynamic.safety.cbf_filter import CbfFilter
from rover_drive_control.dynamic.safety.motor_heat import MotorElectrics
from rover_drive_control.dynamic.safety.park_supervisor import ParkSupervisor
from rover_drive_control.dynamic.terrain import Terrain

BASE = "base_link"


class DynamicMode:
    """Example:
    dyn = DynamicMode(node, wheel_controller, settings)
    u = dyn.update(setpoints, positions, velocities, dt, rates, stale)
    """

    def __init__(self, node, loops, settings):
        self.node, self.s = node, settings
        parts = settings.parts
        observers = {}
        if parts["steer_observer"]:
            for w in WHEELS:
                observers[f"{w}_steer"] = DisturbanceObserver(settings.observer["steer"], 2, True)
        drive_obs = None
        if parts["drive_observer"]:
            drive_obs = DisturbanceObserver(settings.observer["drive"], 1, False)
        self.guard = self.park = None
        if parts["guard"]:
            self.guard = DynamicMode.make_guard(settings)
            self.park = ParkSupervisor(WHEELS, settings.park)
        self.loops = DynamicLoops(loops, WHEELS, observers, drive_obs, self.guard, self.park)
        self.terrain = None
        if parts["slope_term"] or parts["slip"]:
            geometry = GeometryLoader.load(GeometryLoader.default_path())
            self.terrain = Terrain(settings, geometry, WHEELS)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, node)
            self.frames = {}
            node.create_subscription(Imu, "imu", self.on_imu, 50)
        if self.guard is not None:
            node.create_subscription(WheelFeedback, WHEEL_FEEDBACK, self.on_currents, 10)
        self.guard_pub = node.create_publisher(DriveGuard, "guard_report", 10)
        self.slip_pub = node.create_publisher(DriveSlip, "slip_report", 10)
        self.slope_pub = node.create_publisher(SlopeEstimate, "slope_report", 10)
        self.inputs = None  # (positions, velocities, setpoints) of the last loop step

    @staticmethod
    def make_guard(settings):
        motors = RoverValues.motors()
        keys = ("v_bus", "resistance", "ke", "gear_ratio")
        out, rules = {}, {}
        for joint in JOINTS:
            kind = "steer" if joint.endswith("_steer") else "drive"
            if kind == "steer" and not settings.parts["steer_guard"]:
                continue  # steering ratings not measured: drive_parameters.md, section 6
            out[joint] = MotorElectrics(**{k: float(motors[f"{kind}_motor"][k]) for k in keys})
            rules[joint] = settings.guard[kind]
        return CbfFilter(out, rules)

    @staticmethod
    def scaled(gains, observed, ki_scale):
        """The PID's ki times ki_scale on a loop with an observer, which removes steady errors."""
        return replace(gains, ki=gains.ki * ki_scale) if observed else gains

    def update(self, setpoints, positions, velocities, dt, rates, stale):
        self.inputs = (positions, velocities, setpoints)
        slope = {}
        if self.terrain is not None:
            slope = self.terrain.slope(self._seconds(), positions, dt)
        u = self.loops.update(setpoints, positions, velocities, dt, rates, stale, slope)
        if self.terrain is not None:
            self.terrain.learn(dt, setpoints, positions, u)
        return u

    def reset(self):
        """The loops start again: fresh integrators and observers, the slope term from zero."""
        self.loops.reset()
        if self.terrain is not None:
            self.terrain.reset()

    def on_imu(self, msg):
        frame = self._frame(msg.header.frame_id)
        if frame is None or self.inputs is None:
            return
        g, a = msg.angular_velocity, msg.linear_acceleration
        positions, velocities, setpoints = self.inputs
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ground = self.terrain.imu(
            t,
            frame.rotate((g.x, g.y, g.z)),
            frame.rotate((a.x, a.y, a.z)),
            positions,
            velocities,
            setpoints,
            now=self._seconds(),
        )
        if ground and self.guard is not None:
            self.guard.set_ground(ground)

    def on_currents(self, msg):
        """The boards' current sensors, A; NaN means no sensor."""
        currents = {}
        for m in msg.modules:
            currents[f"{m.wheel}_steer"] = m.steer_current
            currents[f"{m.wheel}_drive"] = m.drive_current
        self.guard.set_measured(currents)

    def report(self):
        """Publish the guard, slip and slope messages, and log the alarms once."""
        stamp = self.node.get_clock().now().to_msg()
        if self.guard is not None:
            self.guard_pub.publish(DynamicReports.guard(self.guard, self.park, stamp))
            DynamicReports.log(self.node.get_logger(), self.guard, self.park)
        t = self.terrain
        if t is not None and t.slip_out is not None:
            self.slip_pub.publish(DynamicReports.slip(t.slip_out, stamp))
        if t is not None and t.term is not None:
            self.slope_pub.publish(DynamicReports.slope(t, stamp))
            for old, new in t.learned:
                self.node.get_logger().info(f"slope gain learnt parked: {old:.3f} -> {new:.3f}")
            t.learned.clear()

    def joint_values(self, joint):
        return DynamicReports.joint_values(self.guard, joint) if self.guard is not None else {}

    def _frame(self, frame_id):
        name = frame_id or BASE
        if name not in self.frames:
            if name == BASE:
                self.frames[name] = ImuFrame.from_quaternion(0.0, 0.0, 0.0, 1.0)
            elif self.tf.can_transform(BASE, name, Time()):
                q = self.tf.lookup_transform(BASE, name, Time()).transform.rotation
                self.frames[name] = ImuFrame.from_quaternion(q.x, q.y, q.z, q.w)
            else:
                return None  # the robot description is not up yet
        return self.frames[name]

    def _seconds(self):
        return self.node.get_clock().now().nanoseconds * 1e-9
