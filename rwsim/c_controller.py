"""Software-in-the-loop (SIL): run the C firmware controller inside the Python sim.

firmware/controller/rw_controller.c is the controller that will run on the
ESP32-S3. Here it is compiled into a shared library on the PC and loaded with
ctypes. CController has the same interface as rwsim.controller.Controller, so
simulate_closed_loop() and the scenarios can't tell the difference: the C code
sees the same simulated sensors and drives the same simulated wheel.

Needs a C compiler on the PATH (gcc, clang or cc). On Windows, install
MSYS2 + MinGW-w64 gcc (see firmware/README.md).
"""
import ctypes
import os
import shutil
import subprocess
import sys
from pathlib import Path

from rwsim.controller import SAFE, DAMP, HOLD, SLEW

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "firmware" / "controller"
SOURCES = [SRC_DIR / "rw_controller.c"]
BUILD_DIR = ROOT / "build"

_MODE_TO_C = {SAFE: 0, DAMP: 1, HOLD: 2, SLEW: 3}
_MODE_FROM_C = {v: k for k, v in _MODE_TO_C.items()}


class _Gains(ctypes.Structure):
    _fields_ = [("Kp", ctypes.c_float), ("Ki", ctypes.c_float),
                ("Kd", ctypes.c_float), ("Kd_damp", ctypes.c_float)]


class _Config(ctypes.Structure):
    _fields_ = [("gains", _Gains), ("dt", ctypes.c_float),
                ("slew_rate_max", ctypes.c_float), ("tau_max", ctypes.c_float),
                ("wheel_max_rad_s", ctypes.c_float)]


class _State(ctypes.Structure):
    _fields_ = [("cfg", _Config), ("mode", ctypes.c_int), ("target", ctypes.c_float),
                ("ref", ctypes.c_float), ("integral", ctypes.c_float),
                ("saturated", ctypes.c_bool)]


def find_compiler():
    for name in (os.environ.get("CC"), "gcc", "clang", "cc"):
        if name and shutil.which(name):
            return name
    return None


def _lib_path():
    ext = ".dll" if sys.platform == "win32" else (".dylib" if sys.platform == "darwin" else ".so")
    return BUILD_DIR / f"rw_controller{ext}"


def build(force=False):
    """Compile the C controller into build/ (only if a source changed). Returns the path."""
    out = _lib_path()
    newest_src = max(f.stat().st_mtime for f in SOURCES + [SRC_DIR / "rw_controller.h"])
    if out.exists() and out.stat().st_mtime >= newest_src and not force:
        return out
    cc = find_compiler()
    if cc is None:
        raise RuntimeError("No C compiler found (gcc, clang or cc). See firmware/README.md.")
    BUILD_DIR.mkdir(exist_ok=True)
    # -Wall -Wextra -Werror: firmware should compile with zero warnings.
    # -ffp-contract=off: don't fuse multiply-adds, so PC and ESP32 round the same way.
    cmd = [cc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
           "-shared", "-o", str(out), *map(str, SOURCES), "-lm"]
    if sys.platform == "win32":
        cmd.insert(1, "-static-libgcc")  # so the DLL doesn't need MinGW's runtime DLLs
    else:
        cmd.insert(1, "-fPIC")
    subprocess.run(cmd, check=True)
    return out


_lib = None


def load():
    global _lib
    if _lib is None:
        lib = ctypes.CDLL(str(build()))
        P = ctypes.POINTER(_State)
        f = ctypes.c_float
        lib.rw_default_config.restype = _Config
        lib.rw_init.argtypes = [P, ctypes.POINTER(_Config)]
        lib.rw_set_mode.argtypes = [P, ctypes.c_int, f]
        lib.rw_hold.argtypes = [P, f]
        lib.rw_slew_to.argtypes = [P, f, f]
        lib.rw_update.argtypes = [P, f, f, f]
        lib.rw_update.restype = f
        lib.rw_wrap_angle.argtypes = [f]
        lib.rw_wrap_angle.restype = f
        lib.rw_sizeof_controller.restype = ctypes.c_int
        if lib.rw_sizeof_controller() != ctypes.sizeof(_State):
            raise RuntimeError("rw_controller_t layout doesn't match the ctypes mirror")
        _lib = lib
    return _lib


class CController:
    """Drop-in replacement for rwsim.controller.Controller backed by the C code."""

    def __init__(self, p, gains=None, rate_hz=200.0, slew_rate_max=1.0):
        from rwsim.controller import Gains
        self._lib = load()
        g = gains or Gains()
        cfg = _Config(_Gains(g.Kp, g.Ki, g.Kd, g.Kd_damp), 1.0 / rate_hz,
                      slew_rate_max, p.tau_max, p.wheel_max_rad_s)
        self.p, self.g, self.dt = p, g, 1.0 / rate_hz
        self._s = _State()
        self._lib.rw_init(ctypes.byref(self._s), ctypes.byref(cfg))

    # Read-only views of the C state, named like the Python controller
    mode = property(lambda self: _MODE_FROM_C[self._s.mode])
    ref = property(lambda self: self._s.ref)
    target = property(lambda self: self._s.target)
    integral = property(lambda self: self._s.integral)
    saturated = property(lambda self: self._s.saturated)

    def set_mode(self, mode, theta_now=0.0):
        self._lib.rw_set_mode(ctypes.byref(self._s), _MODE_TO_C[mode], theta_now)

    def hold(self, theta_now):
        self._lib.rw_hold(ctypes.byref(self._s), theta_now)

    def slew_to(self, target, theta_now):
        self._lib.rw_slew_to(ctypes.byref(self._s), target, theta_now)

    def update(self, theta, w_p, Omega):
        return self._lib.rw_update(ctypes.byref(self._s), theta, w_p, Omega)
