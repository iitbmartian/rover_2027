#!/usr/bin/env python3
"""Draws docs/biobox_diagrams.pdf: block diagram, wiring diagram, wiring notes.

python make_diagrams.py            # needs matplotlib
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import FancyBboxPatch, Rectangle

OUT = Path(__file__).with_name("biobox_diagrams.pdf")
PAGE = (11.69, 8.27)  # A4 landscape, inches

C_5V = "#d62828"
C_12V = "#f77f00"
C_SIG = "#1d70b8"
C_GND = "#222222"
C_BOX = "#f1f3f5"
C_EDGE = "#343a40"
GREY = "#444444"


def new_page(title, xlim, ylim):
    fig = plt.figure(figsize=PAGE)
    fig.text(0.5, 0.955, title, ha="center", va="center", fontsize=17, weight="bold")
    ax = fig.add_axes([0.02, 0.03, 0.96, 0.89])
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def box(
    ax, x0, y0, x1, y1, text="", fill=C_BOX, dashed=False, size=9, weight="normal", valign="center"
):
    ax.add_patch(
        FancyBboxPatch(
            (x0, y0),
            x1 - x0,
            y1 - y0,
            boxstyle="round,pad=0,rounding_size=1.2",
            fc=fill,
            ec=C_EDGE,
            lw=1.4,
            ls="--" if dashed else "-",
        )
    )
    if text:
        ty = (y0 + y1) / 2 if valign == "center" else y1 - 2.2
        ax.text(
            (x0 + x1) / 2,
            ty,
            text,
            ha="center",
            va="center" if valign == "center" else "top",
            fontsize=size,
            weight=weight,
            linespacing=1.35,
        )


def wire(ax, pts, color, lw=2.0, dots=()):
    xs, ys = zip(*pts, strict=True)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round")
    for x, y in dots:
        ax.plot([x], [y], "o", color=color, ms=6)


def arrow(ax, p0, p1, text="", color=C_EDGE, text_xy=None, size=8):
    ax.annotate(
        "",
        xy=p1,
        xytext=p0,
        arrowprops={"arrowstyle": "-|>", "color": color, "lw": 1.8, "mutation_scale": 14},
    )
    if text:
        tx, ty = text_xy or ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2 + 1.6)
        ax.text(
            tx,
            ty,
            text,
            ha="center",
            va="bottom",
            fontsize=size,
            color=color,
            linespacing=1.3,
            bbox={"fc": "white", "ec": "none", "pad": 1.0},
        )


def ground(ax, x, y, scale=1.0):
    wire(ax, [(x, y), (x, y - 2)], C_GND, 1.6)
    for i, half in enumerate((2.6, 1.7, 0.8)):
        ax.plot([x - half * scale, x + half * scale], [y - 2 - i * 0.8] * 2, color=C_GND, lw=1.6)


def pin_label(ax, x, y, name, on_left_edge):
    """Pin name written inside a box, next to the pin at (x, y)."""
    ax.text(
        x + (1.0 if on_left_edge else -1.0),
        y,
        name,
        fontsize=8.5,
        va="center",
        ha="left" if on_left_edge else "right",
        weight="bold",
    )


def fuse(ax, x0, x1, y, label):
    ax.add_patch(Rectangle((x0, y - 1.4), x1 - x0, 2.8, fc="white", ec=C_EDGE, lw=1.4))
    ax.text((x0 + x1) / 2, y + 2.4, label, fontsize=8, ha="center")


# --------------------------------------------------------------------------- page 1
def block_diagram():
    fig, ax = new_page("BIOBOX: system block diagram", (0, 120), (0, 80))

    box(
        ax,
        2,
        44,
        32,
        72,
        "Operator laptop\n\ntools/biobox_bench.py\n"
        "(Python, no ROS): saves frames,\nsends relay commands",
        "#e7f5ff",
        size=9.5,
    )
    box(
        ax,
        2,
        6,
        32,
        34,
        "Rover onboard computer\n(Raspberry Pi / NUC)\n\nROS 2 Jazzy nodes\n"
        "src/controls/bio\nBY THE ROS TEAM",
        "#fff9db",
        dashed=True,
        size=9.5,
    )

    box(
        ax,
        44,
        20,
        62,
        58,
        "WiFi network\n(router\n192.168.0.1)\n\nStatic IPs\n"
        "192.168.0.69\n...72\n(settings.h:\nBOX_ID 1..4)",
        "#f8f0fc",
        size=9,
    )

    arrow(ax, (32, 62), (44, 52), "TCP", C_SIG, (36.5, 58.8))
    arrow(ax, (32, 22), (44, 28), "TCP", C_SIG, (36.5, 27))
    arrow(ax, (62, 39), (72, 39), "", C_SIG)
    ax.text(
        67, 41.5, ":5000 feed\n:5001 control", ha="center", fontsize=8, color=C_SIG, linespacing=1.3
    )

    box(ax, 72, 3, 118, 77, "", "#fffdf5")
    ax.text(
        95,
        74.2,
        "BIOBOX board (x4): AI-Thinker ESP32-CAM, biobox.ino",
        ha="center",
        fontsize=9.5,
        weight="bold",
    )
    box(ax, 75, 62, 93, 70, "Camera\nOV2640", size=8.5)
    box(ax, 97, 62, 115, 70, "Feed server :5000\nJPEG frame + stamp, 5 Hz", size=8.5)
    arrow(ax, (93, 66), (97, 66))
    box(
        ax,
        75,
        49,
        115,
        57,
        "Control server :5001  packets [type, length, data]\n"
        "relay_command (led, peltier) and state_request in, state out",
        size=8.5,
    )
    box(
        ax,
        75,
        34,
        115,
        44,
        "biobox_logic.cpp  (plain C++, tested on PC)\n"
        "strict 0|1 values, command timeouts, outputs start OFF",
        "#e6fcf5",
        size=8.5,
    )
    arrow(ax, (95, 49), (95, 44))
    box(ax, 75, 21, 93, 29, "GPIO 12", size=8.5)
    box(ax, 97, 21, 115, 29, "GPIO 13", size=8.5)
    arrow(ax, (84, 34), (84, 29))
    arrow(ax, (106, 34), (106, 29))
    box(ax, 75, 8, 93, 17, "Relay ch. 1\n-> 12 V LED", "#fff4e6", size=8.5)
    box(ax, 97, 8, 115, 17, "Relay ch. 2\n-> 12 V Peltier", "#ffe3e3", size=8.5)
    arrow(ax, (84, 21), (84, 17), color=C_SIG)
    arrow(ax, (106, 21), (106, 17), color=C_SIG)

    ax.text(
        2,
        1.2,
        "Power: ESP32-CAM and the relay coils from a stable 5 V supply (>= 1 A).  "
        "LED, Peltier and fan from a separate 12 V supply.",
        fontsize=8.2,
        color=GREY,
    )
    ax.text(
        2,
        -1.8,
        "Dashed box = written by the ROS team.  It talks to the two TCP "
        "sockets of the board (see docs/INTERFACE.md).",
        fontsize=8.2,
        color=GREY,
    )
    return fig


# --------------------------------------------------------------------------- page 2
def draw_logic_side(ax):
    """5 V supply and the ESP32-CAM."""
    box(ax, 2, 62, 18, 80, "5 V\nsupply\n(>= 1 A)", "#ffe3e3", size=9)
    ax.text(17, 74.6, "+", fontsize=12, ha="right", weight="bold", color=C_5V)
    ax.text(17, 66.6, "-", fontsize=12, ha="right", weight="bold")
    box(
        ax,
        30,
        54,
        58,
        86,
        "ESP32-CAM\n(AI-Thinker)",
        "#e7f5ff",
        size=10,
        weight="bold",
        valign="top",
    )
    for y, name in ((74, "5V"), (66, "GND")):
        pin_label(ax, 30, y, name, True)
    for y, name in ((80, "IO12"), (70, "IO13")):
        pin_label(ax, 58, y, name, False)
    wire(ax, [(18, 74), (30, 74)], C_5V, dots=[(24, 74)])
    wire(ax, [(18, 66), (21, 66)], C_GND, 1.6)
    ground(ax, 21, 66, 0.8)
    wire(ax, [(30, 66), (27.2, 66)], C_GND, 1.6)
    ground(ax, 27.2, 66, 0.7)


def draw_relay(ax):
    """The 2-channel relay module, its control header and the 5 V feed."""
    box(
        ax,
        70,
        18,
        104,
        64,
        "2-CHANNEL RELAY MODULE\nHL-52S, 5 V coils, 10 A contacts",
        "#fff4e6",
        size=9.5,
        weight="bold",
        valign="top",
    )
    for y, name in ((50, "IN1"), (44, "IN2"), (38, "VCC"), (32, "GND")):
        pin_label(ax, 70, y, name, True)
    ax.text(
        71,
        24.5,
        "control header\n(J2 / J3: follow the\nprinted names)",
        fontsize=7.4,
        color=GREY,
        va="center",
        linespacing=1.3,
    )
    for y, name in ((50, "NO"), (46, "COM"), (42, "NC")):
        pin_label(ax, 104, y, name, False)
    for y, name in ((32, "NO"), (28, "COM"), (24, "NC")):
        pin_label(ax, 104, y, name, False)
    ax.text(87, 47, "CHANNEL 1", fontsize=8, ha="center", color=GREY)
    ax.text(87, 29, "CHANNEL 2", fontsize=8, ha="center", color=GREY)
    # signals: IO12 -> IN1 (LED), IO13 -> IN2 (Peltier). No pull-down: the module is active-low.
    wire(ax, [(58, 80), (66, 80), (66, 50), (70, 50)], C_SIG)
    wire(ax, [(58, 70), (64, 70), (64, 44), (70, 44)], C_SIG)
    # 5 V to the coils, ground
    wire(ax, [(24, 74), (24, 38), (70, 38)], C_5V)
    wire(ax, [(70, 32), (67, 32)], C_GND, 1.6)
    ground(ax, 67, 32, 0.8)


def draw_load_side(ax):
    """12 V supply, fuse, the two switched loads and the fan."""
    box(ax, 84, 68, 100, 88, "12 V\nsupply\n(>= 10 A)", "#fff4e6", size=9)
    ax.text(98.5, 82.6, "+", fontsize=12, ha="right", weight="bold", color=C_12V)
    ax.text(98.5, 74.6, "-", fontsize=12, ha="right", weight="bold")
    wire(ax, [(100, 82), (103, 82)], C_12V)
    fuse(ax, 103, 109, 82, "fuse 10 A")
    wire(ax, [(109, 82), (115, 82), (115, 80), (120, 80)], C_12V)
    wire(ax, [(100, 74), (103, 74)], C_GND, 1.6)
    ground(ax, 103, 74, 0.8)
    # fan, always on
    box(ax, 120, 70, 134, 84, "12 V FAN\n(hot-side\nheatsink)", size=8.5)
    ax.text(121, 80, "+", fontsize=10, weight="bold", color=C_12V, va="center")
    wire(ax, [(120, 74), (116, 74)], C_GND, 1.6)
    ground(ax, 116, 74, 0.7)
    # channel 1: LED
    wire(ax, [(104, 50), (118, 50)], C_12V)
    box(ax, 118, 44, 134, 62, "12 V\nLED", "#fff9db", size=9, valign="top")
    ax.text(119.2, 50, "+", fontsize=10, weight="bold", color=C_12V, va="center")
    wire(ax, [(118, 58), (114, 58)], C_GND, 1.6)
    ground(ax, 114, 58, 0.8)
    wire(ax, [(104, 46), (109, 46)], C_12V)
    ax.text(110, 46, "+12 V\n(fused)", fontsize=7.6, color=C_12V, va="center", weight="bold")
    # channel 2: Peltier
    wire(ax, [(104, 32), (118, 32)], C_12V)
    box(ax, 118, 18, 134, 38, "PELTIER\nTEC1-12706", "#ffe3e3", size=9, valign="top")
    ax.text(119.2, 32, "red +", fontsize=8, color=C_12V, va="center", weight="bold")
    ax.text(119.2, 24, "black -", fontsize=8, va="center", weight="bold")
    wire(ax, [(118, 24), (114, 24)], C_GND, 1.6)
    ground(ax, 114, 24, 0.8)
    wire(ax, [(104, 28), (109, 28)], C_12V)
    ax.text(110, 28, "+12 V\n(fused)", fontsize=7.6, color=C_12V, va="center", weight="bold")
    ax.text(
        126,
        14,
        "heatsink + fan on the\nHOT side, always",
        fontsize=8,
        ha="center",
        color=C_5V,
        weight="bold",
    )


def draw_legend(ax):
    lx, ly = 2, 31
    ax.text(lx, ly + 2, "Legend", fontsize=9, weight="bold")
    entries = (
        (C_5V, "+5 V (ESP32-CAM and relay coils)"),
        (C_12V, "+12 V: COM = fused 12 V, NO = load (+). Load (-) to GND"),
        (C_SIG, "3.3 V logic: IO12 -> IN1, IO13 -> IN2"),
        (C_GND, "GND: every ground symbol is ONE common ground"),
    )
    for i, (color, text) in enumerate(entries):
        wire(ax, [(lx, ly - 2 - i * 3), (lx + 5, ly - 2 - i * 3)], color, 2.4)
        ax.text(lx + 6.5, ly - 2 - i * 3, text, fontsize=7.8, va="center")
    ax.text(
        2,
        15,
        "Active-low module: do NOT add a pull-down on IN1/IN2.\n"
        "Check which terminal is NO / COM / NC with a meter (relay off:\n"
        "COM-NC conducts, COM-NO is open). Use COM and NO.",
        fontsize=7.8,
        color=C_5V,
        va="top",
        linespacing=1.4,
    )
    ax.text(
        2,
        -2.5,
        "Channel assignment (IN1 = LED, IN2 = Peltier) and the GPIO numbers are set "
        "in settings.h (LED_PIN, PELTIER_PIN).",
        fontsize=8.2,
        color=GREY,
    )


def wiring_diagram():
    fig, ax = new_page(
        "BIOBOX: wiring diagram (ESP32-CAM, 2-channel relay, 12 V LED and Peltier)",
        (0, 136),
        (0, 92),
    )
    draw_logic_side(ax)
    draw_relay(ax)
    draw_load_side(ax)
    draw_legend(ax)
    return fig


# --------------------------------------------------------------------------- page 3
NOTES = """\
PIN MAP (settings.h)
  GPIO 12   -> relay IN1   channel 1: 12 V LED
  GPIO 13   -> relay IN2   channel 2: 12 V Peltier
  5V / GND  Power          stable 5 V, 1 A or more (a weak supply causes resets)
  GPIO 0, 1/3: do not use   (camera clock, serial).   GPIO 12 / 13 are SD-card pins.
  GPIO 12 is a boot strapping pin: if the board will not boot with the relay connected,
  see docs/INTERFACE.md (move that input to GPIO 2, 4, 14 or 15).
  The channel order and the two GPIO numbers are set in settings.h. Change them there if your
  harness is wired differently.

BIOBOX V1 CARRIER PCB (measured with a meter)
  J2 (4-pin): pins 2 and 3 = ESP32-CAM IO12 and IO13 (relay IN1 / IN2).  J3: 5 V only.
  J2 pins 1 and 4 not measured yet.  If the wrong relay switches, swap LED_PIN / PELTIER_PIN.

RELAY MODULE (HL-52S, 2 channels, 5 V coils, 10 A contacts)
  Control header (names are printed next to the connectors J2 / J3, follow the names,
  not the wire colours): IN1, IN2, VCC (5 V), GND. If the module has a VCC / JD-VCC jumper,
  leave it fitted when the coils run from the same 5 V as the ESP.
  Each channel has 3 screw terminals: COM (common), NO (normally open), NC (normally closed).
  Find them with a meter, relay off: COM-NC conducts, COM-NO is open. Use COM and NO.
  Wiring per channel:  fused 12 V (+) -> COM,   NO -> load (+),   load (-) -> 12 V GND.
  With NO the load is off whenever the ESP is off, crashed or unplugged.
  The module is ACTIVE-LOW: a channel closes when its IN pin is pulled LOW. The firmware
  releases the pin for "off" (RELAY_ACTIVE_LOW 1). Do not add a pull-down on IN1/IN2.
  After boot both indicator LEDs on the module must be OFF. A channel may twitch once at
  power-up.
  A relay cannot do PWM and wears out when switched fast: no more than once every few seconds.

SAFETY
  1. Heatsink + fan on the hot side BEFORE the first power-on (a bare Peltier can destroy itself
     in under a minute). Keep the fan on whenever the Peltier is on.
  2. Fuse the 12 V line (10 A for the Peltier + LED + fan), wire rated for 8 A or more.
     Each relay contact is rated 10 A at 28 V DC: keep the Peltier near 6 A.
  3. The board switches the Peltier OFF by itself if "peltier=1" is not repeated within
     PELTIER_COMMAND_TIMEOUT_MS (10 s). The controller must send it again every few seconds.
  4. Outputs start OFF at power-up.

POWER AND GROUND
  ESP32-CAM and relay coils (about 70 mA each): one 5 V supply.   LED, Peltier, fan: 12 V.
  Join all grounds (5 V GND, ESP GND, relay GND, 12 V GND). Without a common ground the relay
  does not get a usable signal.

NETWORK
  Each board has a static IP set in settings.h: last octet = 68 + BOX_ID
  (box 1 = 192.168.0.69 ... box 4 = .72), gateway 192.168.0.1.
  WiFi name/password go in secrets.h (copy secrets.example.h; never commit it).
  Feed: <ip>:5000   Control: <ip>:5001   (TCP, one client each at a time)
"""


def notes_page():
    fig = plt.figure(figsize=PAGE)
    fig.text(
        0.5,
        0.955,
        "BIOBOX: wiring notes and safety",
        ha="center",
        va="center",
        fontsize=17,
        weight="bold",
    )
    fig.text(
        0.04, 0.91, NOTES, ha="left", va="top", family="monospace", fontsize=8.0, linespacing=1.45
    )
    return fig


def main():
    with PdfPages(OUT) as pdf:
        pdf.infodict()["Title"] = "BIOBOX block and wiring diagrams"
        for make in (block_diagram, wiring_diagram, notes_page):
            fig = make()
            pdf.savefig(fig)
            plt.close(fig)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
