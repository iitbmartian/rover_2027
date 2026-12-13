#!/usr/bin/env python3
"""Graphs of a recorded Unity bench run: python3 plot_bag.py <bag folder> [out folder] [joints...]

One PNG per wheel loop (default every joint that moved): setpoint and measured, the P, I, D, and
feedforward terms, the slope and observer pushes, the output against the safety filter's window, and
current and heat; and one of the rover (pitch, roll, k_slope, guard alarm). The run needs
ROVER_DEBUG_TERMS=1 (env.sh sets it) and the diagnostics at 20 Hz (make_stage_b.py).
"""

import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

DIAG, SLOPE, GUARD = "/mobility/diagnostics", "/mobility/slope", "/mobility/guard"
HUES = ["#0072b2", "#d55e00", "#009e73", "#cc79a7", "#e69f00", "#56b4e9"]
PANELS = [
    ("setpoint and measured", ["setpoint", "measured"]),
    ("loop terms (duty)", ["t_ff", "t_p", "t_i", "t_d"]),
    ("pushes (duty)", ["t_slope", "t_eso"]),
    ("output and filter window (duty)", ["effort", "duty_low", "duty_high"]),
    ("motor current (A)", ["current"]),
    ("heat, 1 = the rating's limit", ["heat"]),
]


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=""),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    joints, slope, guard = {}, [], []
    t0 = None
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in (DIAG, SLOPE, GUARD):
            continue
        msg = deserialize_message(raw, get_message(types[topic]))
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        t0 = t if t0 is None else t0
        t -= t0
        if topic == DIAG:
            for st in msg.status:
                name = st.name.replace("mobility/", "")
                if "_" not in name or name == "controller":
                    continue
                kv = {}
                for v in st.values:
                    try:
                        kv[v.key] = float(v.value)
                    except ValueError:
                        pass
                if "setpoint" in kv and "error" in kv:
                    kv["measured"] = kv["setpoint"] - kv["error"]
                joints.setdefault(name, []).append((t, kv))
        elif topic == SLOPE:
            slope.append((t, msg.pitch, msg.roll, msg.k_slope, msg.trust))
        else:
            guard.append((t, msg.alarm))
    return joints, np.array(slope), np.array(guard)


def series(rows, key):
    pts = [(t, kv[key]) for t, kv in rows if key in kv]
    return np.array(pts).reshape(-1, 2)


def plot_joint(name, rows, out):
    fig, axes = plt.subplots(len(PANELS), 1, figsize=(11, 14), sharex=True)
    for ax, (title, keys) in zip(axes, PANELS, strict=True):
        for i, k in enumerate(keys):
            s = series(rows, k)
            if len(s):
                ax.plot(s[:, 0], s[:, 1], color=HUES[i], lw=1.4, label=k)
        ax.set_title(title, loc="left", fontsize=10)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", ncol=4, fontsize=8, frameon=False)
    axes[-1].set_xlabel("time in the run, s (Unity's clock)")
    fig.suptitle(name)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


def plot_rover(slope, guard, out):
    fig, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    if len(slope):
        axes[0].plot(slope[:, 0], np.degrees(slope[:, 1]), color=HUES[0], label="pitch")
        axes[0].plot(slope[:, 0], np.degrees(slope[:, 2]), color=HUES[1], label="roll")
        axes[1].plot(slope[:, 0], slope[:, 3], color=HUES[2], label="k_slope")
        axes[1].plot(slope[:, 0], slope[:, 4], color=HUES[3], label="trust")
    if len(guard):
        axes[2].step(guard[:, 0], guard[:, 1], color=HUES[4], where="post", label="alarm")
    for ax, t in zip(
        axes, ["pitch and roll (deg)", "k_slope and trust", "guard alarm"], strict=True
    ):
        ax.set_title(t, loc="left", fontsize=10)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", frameon=False, fontsize=8)
    axes[2].set_yticks([0, 1, 2, 3], ["none", "alarm", "retrace", "hold"])
    axes[2].set_xlabel("time in the run, s")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    bag = os.path.expanduser(sys.argv[1])
    out = sys.argv[2] if len(sys.argv) > 2 else bag.rstrip("/") + "_plots"
    os.makedirs(out, exist_ok=True)
    joints, slope, guard = read(bag)
    want = sys.argv[3:] or [
        j
        for j, rows in joints.items()
        if np.ptp(series(rows, "effort")[:, 1] if len(series(rows, "effort")) else [0]) > 0.02
    ]
    for j in want:
        if j in joints:
            plot_joint(j, joints[j], os.path.join(out, f"{j}.png"))
    plot_rover(slope, guard, os.path.join(out, "rover.png"))
    print("wrote", out, "joints:", ", ".join(want) or "none moved")


main()
