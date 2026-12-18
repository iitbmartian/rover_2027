"""The portable board C of firmware/stm32/common, built for the PC and loaded through ctypes."""

import ctypes
import subprocess
from pathlib import Path

COMMON = Path(__file__).resolve().parents[5] / "firmware" / "stm32" / "common"


class CLibrary:
    """Compiles the C files of firmware/stm32/common into one shared library.

    Example:
        library = CLibrary(tmp_path).load()
        library.motor_frame_pack(ctypes.byref(sample), buffer)
    """

    def __init__(self, folder):
        self._folder = Path(folder)

    def load(self):
        """The loaded library; the compile uses the flags the board code is held to."""
        sources = sorted(str(p) for p in COMMON.glob("*.c"))
        target = self._folder / "common.so"
        command = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC"]
        command += [f"-I{COMMON}", *sources, "-lm", "-o", str(target)]
        subprocess.run(command, check=True)
        return ctypes.CDLL(str(target))


class MotorSample(ctypes.Structure):
    """MotorSample of motor_frame.h."""

    _fields_ = [
        ("board_time", ctypes.c_uint8),
        ("limit1", ctypes.c_bool),
        ("limit2", ctypes.c_bool),
        ("current", ctypes.c_int8),
        ("encoder", ctypes.c_uint16),
        ("magnet", ctypes.c_uint16),
        ("rate", ctypes.c_int16),
    ]
