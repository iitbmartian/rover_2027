"""The bounded, model based PID auto tuner of the eight wheel loops.

Run with `ros2 launch rover_bringup mobility.launch.py autotune:=true`, which starts it in place
of swerve_kinematics and sets gain_changes true on wheel_controller; values are in
configs/mobility/nodes/autotune.yaml. It is then the only publisher of the wheel setpoints.
wheel_controller keeps running the loops and all of its safety logic; this node chooses
setpoints, logs what happens, and changes gains through wheel_controller's parameters. The run
itself is tuning/run/tuning_run.py. It ends after one run, with the report in output_dir.
"""

import os
import sys

from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rover_drive_joints.joint_names import DRIVE_JOINTS, JOINTS, STEER_JOINTS
from rover_drive_joints.messages.feedback_subscription import FeedbackSubscription
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_msgs.msg import AutotuneStatus, DriveStatus
from rover_node_kit.node.parameters import RequiredSettings
from rover_node_kit.node.runner import NodeProcess
from rover_node_kit.safety.brake_client import BrakeClient
from rover_node_kit.safety.brake_follower import BrakeFollower
from sensor_msgs.msg import JointState

from rover_drive_control.settings import PackageFiles
from rover_drive_control.state_subscription import StateSubscription
from rover_drive_control.tuning.gate.observer_gate import ObserverGateSettings
from rover_drive_control.tuning.gate.tune_settings import ExcitationSettings, TuneSettings
from rover_drive_control.tuning.run.controller_gains import ControllerGains
from rover_drive_control.tuning.run.run_options import TOP, RunOptions
from rover_drive_control.tuning.run.run_report import RunReport
from rover_drive_control.tuning.run.sample_log import SampleLog
from rover_drive_control.tuning.run.tuning_run import TuningRun

PHASES = {"wait": AutotuneStatus.WAIT, "precheck": AutotuneStatus.PRECHECK}
PHASES.update(settle=AutotuneStatus.SETTLE, excite=AutotuneStatus.EXCITE, fit=AutotuneStatus.FIT)
PHASES.update(applying=AutotuneStatus.APPLYING)


class AutotuneNode(Node):
    """Example:
    node = AutotuneNode(cli_args=PackageFiles().cli_args("autotune"))
    """

    def __init__(self, exit_when_done=False, **node_kwargs):
        """exit_when_done: shut the process's ROS context down after the run (ros2 run)."""
        super().__init__("autotune", **node_kwargs)
        self.exit_when_done = exit_when_done
        read = RequiredSettings(self, PackageFiles.source(self.get_name())).read
        top = {name: read(name) for name in TOP}
        problems = RunOptions.problems(top)
        settings = {lp: TuneSettings.read(read, lp) for lp in ("drive", "steer")}
        excitation = {lp: ExcitationSettings.read(read, lp) for lp in ("drive", "steer")}
        for lp, s in settings.items():
            problems += s.problems(lp)
        if problems:
            raise ValueError("configs/mobility/nodes/autotune.yaml: " + "; ".join(problems))
        options = RunOptions(
            ts=1.0 / top["update_rate"],
            wheels=tuple(top["wheels"]),
            apply=bool(top["apply"]),
            verify=bool(top["verify"]),
            verify_baseline=bool(top["verify_baseline"]),
            loops=tuple(top["loops"]),
            max_duration=top["max_duration"],
            wait_timeout=top["wait_timeout"],
            precheck_time=top["precheck_time"],
            sat_abort_time=top["sat_abort_time"],
            consistency_tol=top["consistency_tol"],
            drive_common=bool(top["drive_common_mode"]),
            observer_gate=bool(top["observer_gate"]),
            observer_settings=ObserverGateSettings.read(read, "steer.observer_gate"),
            wheel_radius=GeometryLoader.load(GeometryLoader.default_path()).wheel_radius,
        )
        self.out_dir = str(top["output_dir"]) or os.path.expanduser("~/.ros/mobility_autotune")
        self.domain = str(top["domain"])
        self.code = None
        self.last_fb = {}
        self.log = SampleLog(JOINTS)
        chosen = tuple(options.wheels)
        kind_joints = {
            "drive": [j for j in DRIVE_JOINTS if j.split("_")[0] in chosen],
            "steer": [j for j in STEER_JOINTS if j.split("_")[0] in chosen],
        }
        self.joints = kind_joints["drive"] + kind_joints["steer"]
        self.sp_pub = self.create_publisher(JointState, "wheel_targets", 10)
        self.status_pub = self.create_publisher(AutotuneStatus, "autotune_status", 10)
        self.gains = ControllerGains(AsyncParameterClient(self, "wheel_controller"))
        self.run = TuningRun(self, self.log, options, settings, excitation, kind_joints)
        FeedbackSubscription.create(self, self.on_feedback, qos=50)
        self.create_subscription(JointState, "wheel_effort", self.on_effort, 50)
        StateSubscription.create(self, "drive_state", self.on_state, DriveStatus)
        BrakeFollower(self, self.on_brake)
        self.brake_client = BrakeClient(self, 0.02)
        self.create_timer(options.ts, self.tick)
        self.get_logger().info(
            f"autotune up: wheels {list(options.wheels)}, loops {list(options.loops)}, "
            f"apply {options.apply}, "
            f"verify {options.verify} -> {self.out_dir}"
        )

    # -- the run's io ----------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh(self):
        now = self.now()
        return all(now - self.last_fb.get(j, -1e9) < 0.3 for j in self.joints)

    def publish(self, steer=None, drive=None, rate=None):
        steer, drive, rate = steer or {}, drive or {}, rate or {}
        msg = JointStateMsg.make(
            self.get_clock().now().to_msg(),
            JOINTS,
            position=[steer.get(j, 0.0) for j in STEER_JOINTS] + [float("nan")] * len(DRIVE_JOINTS),
            velocity=[rate.get(j, 0.0) for j in STEER_JOINTS]
            + [drive.get(j, 0.0) for j in DRIVE_JOINTS],
        )
        self.sp_pub.publish(msg)

    def request_brake(self):
        """An abort asks for the brake: it cuts the effort of every motor, where the old e-stop
        kept pushing to the last setpoint."""
        self.brake_client.stop()

    def set_gains(self, gains):
        return self.gains.set(gains)

    def status(self, text, warn, phase, joint):
        # one call site per severity: rclpy keeps one severity for each line that logs
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        msg = AutotuneStatus(phase=PHASES.get(phase, AutotuneStatus.WAIT), joint=joint)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.warning, msg.text = bool(warn), text
        self.status_pub.publish(msg)

    def finish(self, summary, code):
        report = RunReport.write(self.out_dir, self.domain, summary, self.run)
        phase = AutotuneStatus.FINISHED if code == 0 else AutotuneStatus.ABORTED
        self.run.phase = {AutotuneStatus.FINISHED: "finished"}.get(phase, "aborted")
        self.status(f"FINISHED: {summary}. Report: {report}", code != 0, "", "")
        self.code = code

    # -- inputs ------------------------------------------------------------------------
    def tick(self):
        if self.run.gains0 is None:
            self.run.gains0 = self.gains.current()
        self.run.tick()
        if self.code is not None and self.exit_when_done:
            self.context.try_shutdown()

    def on_feedback(self, pos, vel, present, stamp):
        now = self.now()
        for j in present:
            if j in STEER_JOINTS:
                self.log.add(j, "y", now, pos[j])
                if j in vel:
                    self.log.add(j, "r", now, vel[j])
            elif j in vel:
                self.log.add(j, "y", now, vel[j])
            self.last_fb[j] = now
        if stamp.sec or stamp.nanosec:
            self.log.arrivals.append((now, stamp.sec + stamp.nanosec * 1e-9))

    def on_effort(self, msg):
        now = self.now()
        for j, u in zip(msg.name, msg.effort, strict=False):
            if j in self.log.d:
                self.log.add(j, "u", now, u)

    def on_state(self, msg):
        self.run.running = msg.state == DriveStatus.RUNNING

    def on_brake(self, engaged):
        self.run.brake = engaged

    def stop(self):
        """Leave the wheels on zero setpoints."""
        self.publish()


def main():
    """ros2 run rover_drive_control autotune; exits 0 after a run, 1 after an abort."""
    made = []

    def make():
        made.append(AutotuneNode(exit_when_done=True))
        return made[-1]

    NodeProcess.run(make, on_exit=AutotuneNode.stop)
    sys.exit(made[0].code if made and made[0].code is not None else 1)
