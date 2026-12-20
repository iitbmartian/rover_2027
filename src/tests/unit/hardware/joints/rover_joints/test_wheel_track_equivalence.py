"""The same board values give the same angles and speeds as the WheelTrack of the old drive control.

The sequences are synthetic. GOLDEN holds what that WheelTrack (rover_drive_control.estimation of
pull request 196) gave for them, taken once. The board values reach the new one in the nested
messages of rover_msgs, where the old one read flat fields.
"""

import math

import pytest
from builtin_interfaces.msg import Time
from rover_joints.calibration.harmonic_correction import HarmonicCorrection
from rover_joints.calibration.wheel_calibration import MotorCalibration, WheelCalibration
from rover_joints.wheels.drive.drive_counter import DriveCounterSettings
from rover_joints.wheels.wheel_track import WheelTrack, WheelTrackSettings
from rover_msgs.msg import Stm32Encoder, Stm32Imu, Stm32MagneticEncoder, Stm32MotorState

pytestmark = pytest.mark.unit

STEPS = 300
EVERY = 25  # the numbers of GOLDEN are every 25th step and the last one
SETTINGS = WheelTrackSettings(
    drive=DriveCounterSettings(ticks_per_rev=10562.0, rate_window=0.04),
    calibration=WheelCalibration(
        steer=MotorCalibration(
            magnet_zero=811,
            harmonics=HarmonicCorrection(a1=3.0, b1=-2.0, a2=1.0, b2=1.5),
        ),
        drive=MotorCalibration(quad_sign=-1),
    ),
)


def raw_values(i):
    """What the board sends at step i (10 ms apart): plain numbers, one dict per motor, and ready.

    The drive speeds up and wraps its count; the steering turns 6 degrees a second and back, its
    magnet and quadrature counts moving together; two frames are lost and the board is not ready
    for a while; the board clock wraps every 64 ms.
    """
    t = 20.0 + i * 0.010
    ms = float(round(t * 1000.0) % 64)
    drive = 65400.0 + 0.5 * i * i * 0.2
    turn = 300.0 * math.sin(i / 60.0)  # magnet counts from 811
    magnet = (811.0 + turn) % 4096.0
    quad = (4000.0 + turn * 16128.0 / 4096.0) % 65536.0
    steer = {
        "board_time": ms,
        "encoder": float(round(quad)),
        "magnet": float(round(magnet)),
        "rate": 0.3 * math.cos(i / 60.0),
        "limit1": 1 if i == 100 else 0,
    }
    drive = {"board_time": ms, "encoder": float(round(drive) % 65536)}
    ready = not 150 <= i < 170
    if i in (60, 61):
        steer["magnet"] = math.nan
    return t, steer, drive, ready


def stamp(seconds):
    return Time(sec=int(seconds), nanosec=round((seconds % 1.0) * 1e9))


def motor(t, values):
    nan = math.nan
    return Stm32MotorState(
        stamp=stamp(t),
        board_time=values["board_time"],
        board_time_range=64.0,
        encoder=Stm32Encoder(count=values["encoder"], range=65536.0),
        magnetic_encoder=Stm32MagneticEncoder(count=values.get("magnet", nan), range=4096.0),
        imu=Stm32Imu(gyro_rate=values.get("rate", nan)),
        current=0.5,
        limit1=values.get("limit1", 0),
        limit2=0,
    )


def known(value):
    return None if value is None else round(value, 9)


def sample(track):
    return (
        known(track.angle),
        known(track.angle_rate),
        known(track.position),
        known(track.speed),
        track.limit1,
    )


def replay():
    track = WheelTrack(SETTINGS)
    found = []
    for i in range(STEPS):
        t, steer, drive, ready = raw_values(i)
        track.take(t, motor(t, steer), motor(t, drive), ready)
        if i % EVERY == 0 or i == STEPS - 1:
            found.append(sample(track))
    return found


NAMES = ("angle", "rate", "position", "speed", "limit1")
GOLDEN = [  # angle, angle_rate, position, speed, limit1; None: unknown
    (0.0, 0.29968533, 0.0, None, False),
    (0.186687644, 0.274332514, -0.036882928, -0.267698673, False),
    (0.341703197, 0.201723426, -0.148721485, -0.565141644, False),
    (0.438355993, 0.094596662, -0.334325899, -0.862584614, False),
    (0.459858302, -0.028716902, -0.594885941, -1.160027585, True),
    (0.402077365, -0.147116606, -0.92921184, -1.457470555, False),
    (None, 0.0, -1.320646789, None, False),  # the board was not ready
    (0.104013054, -0.292442677, -1.821540751, -2.052356496, False),
    (-0.086841053, -0.294501737, -2.379543763, -2.349799466, False),
    (-0.262634298, -0.246167467, -3.011312633, -2.647242437, False),
    (-0.393534268, -0.155710529, -3.71803713, -2.944685407, False),
    (-0.457035719, -0.038609361, -4.498527485, -3.242128378, False),
    (-0.443813995, 0.080292194, -5.318280311, -3.539571348, False),
]


def test_the_new_track_gives_what_the_old_one_gave():
    found = replay()
    assert len(found) == len(GOLDEN)
    for step, (new, old) in enumerate(zip(found, GOLDEN, strict=True)):
        for name, a, b in zip(
            ("angle", "rate", "position", "speed", "limit1"), new, old, strict=True
        ):
            if b is None or isinstance(b, bool):
                assert a == b, f"sample {step} {name}"
            else:
                assert a == pytest.approx(b, abs=1e-6), f"sample {step} {name}"
