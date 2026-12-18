#!/usr/bin/env python3
"""Run one wheel's drive and steering motor by duty, with its sensors shown.

python3 wheel_gui.py fr|fl|br|bl (see README.md here).
"""
# Needs CAN and the board nodes running, and mobility stopped: it publishes hw/<w>/command.
# A motor runs only while its button is held, for at most MAX_PRESS seconds. Releasing, leaving or
# closing the window, or an engaged brake sends zero. The board stops 200 ms after the last frame.

import math
import sys
import time
import tkinter as tk

import rclpy
from bench.command_signs import CommandSigns
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_msgs.msg import BoardHeartbeat, Stm32BoardCommand, Stm32BoardState
from std_msgs.msg import Bool

WHEELS = ("fl", "fr", "bl", "br")
MAX_DUTY = 0.9  # max_duty of real_drive.yaml
MAX_PRESS = 3.0  # s, a release lost on a stalled link must not leave the motor running
BUTTONS = (  # text, motor, sign (contract: drive + forward, steering + left)
    ("DRIVE forward", "drive", 1),
    ("DRIVE backward", "drive", -1),
    ("STEER left", "steer", 1),
    ("STEER right", "steer", -1),
)


class WheelGui(Node):
    def __init__(self, root, wheel):
        super().__init__("wheel_gui")
        self.wheel = wheel
        self.root, self.held, self.since, self.zeros = root, None, 0.0, 0
        self.brake, self.state, self.state_time = False, None, 0.0
        self.signs = CommandSigns.load()
        self.ready = False
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.duty = self.create_publisher(Stm32BoardCommand, f"/hw/{wheel}/command", 1)
        self.create_subscription(Stm32BoardState, f"/hw/{wheel}/state", self.on_state, best)
        self.create_subscription(BoardHeartbeat, f"/hw/{wheel}/health", self.on_health, latched)
        self.create_subscription(Bool, "/safety/brake", self.on_brake, best)

        root.title(f"{self.wheel} wheel test")
        self.power = tk.DoubleVar(value=0.10)
        tk.Label(root, text="power (duty, 1.0 = full)").pack(padx=12, pady=(10, 0))
        tk.Scale(
            root,
            variable=self.power,
            from_=0.0,
            to=MAX_DUTY,
            resolution=0.01,
            orient="horizontal",
            length=320,
        ).pack(padx=12)
        for text, motor, sign in BUTTONS:
            b = tk.Button(root, text=f"hold: {text}", width=28, height=2, takefocus=0)
            b.bind("<ButtonPress-1>", lambda _e, m=motor, s=sign: self.press(m, s))
            b.bind("<ButtonRelease-1>", lambda _e: self.release())
            b.pack(padx=12, pady=3)
        tk.Button(
            root, text="STOP", width=28, height=2, bg="#c62828", fg="white", command=self.release
        ).pack(padx=12, pady=8)
        self.info = tk.StringVar(value="waiting for sensors")
        tk.Label(root, textvariable=self.info, font=("TkFixedFont", 11), justify="left").pack(
            anchor="w", padx=12, pady=(0, 10)
        )
        root.bind("<FocusOut>", lambda e: self.release() if e.widget is root else None)

    def on_state(self, msg):
        if msg.board == self.wheel:
            self.state, self.state_time = msg, time.monotonic()

    def on_health(self, msg):
        self.ready = msg.ready

    def on_brake(self, msg):
        self.brake = msg.data
        if msg.data:
            self.release()

    def press(self, motor, sign):
        if not self.brake:
            self.held, self.since = (motor, sign), time.monotonic()

    def release(self):
        if self.held:
            self.held, self.zeros = None, 10
            self.send({})

    def send(self, effort):
        msg = Stm32BoardCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        for motor, name in ((msg.motor1, "steer"), (msg.motor2, "drive")):
            joint = f"{self.wheel}_{name}"
            motor.duty = float(effort.get(joint, 0.0)) * self.signs.of(joint)
        self.duty.publish(msg)

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        for _ in range(20):  # drain the sensor frames
            rclpy.spin_once(self, timeout_sec=0.0)
        now = time.monotonic()
        if self.held and now - self.since > MAX_PRESS:
            self.release()
        if self.held:
            motor, sign = self.held
            self.send({f"{self.wheel}_{motor}": sign * self.power.get()})
        elif self.zeros:
            self.zeros -= 1
            self.send({})
        self.show(now)
        self.root.after(20, self.tick)

    def show(self, now):
        s = self.state
        if s is None or now - self.state_time > 0.5:
            self.info.set(f"no sensor data from {self.wheel}")
            return
        flags = [
            text
            for on, text in (
                (self.ready, "ready"),
                (s.motor1.limit1 == 1, "LEFT LIMIT"),
                (s.motor1.limit2 == 1, "RIGHT LIMIT"),
            )
            if on
        ]
        running = f"{self.held[0]} {self.held[1] * self.power.get():+.2f}" if self.held else "off"
        angle = self.signs.reading(f"{self.wheel}_steer", s.motor1.angle)
        speed = self.signs.reading(f"{self.wheel}_drive", s.motor2.velocity)
        self.info.set(
            f"motor        {running}\n"
            f"steer angle  {math.degrees(angle):7.1f} deg  (+ left)\n"
            f"drive speed  {speed:7.3f} rad/s (+ forward)\n"
            f"board        {', '.join(flags) or 'not ready'}"
            + ("\nBRAKE ENGAGED" if self.brake else "")
        )


def main():
    wheel = sys.argv[1] if len(sys.argv) > 1 else ""
    if wheel not in WHEELS:
        sys.exit("use: wheel_gui.py fr|fl|br|bl")
    rclpy.init()
    root = tk.Tk()
    gui = WheelGui(root, wheel)
    gui.tick()
    try:
        root.mainloop()
    finally:
        gui.send({})
        gui.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
