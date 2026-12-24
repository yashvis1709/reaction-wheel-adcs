"""Software-in-the-loop (SIL): run the C firmware inside the Python sim.

The firmware is compiled into a shared library on the PC and loaded with
ctypes. Two levels can be tested:

  CController - just the control law (firmware/controller/rw_controller.c)
  CApp        - the whole flight application (firmware/app/rw_app.c): sensor
                reads through the HAL, wheel speed from encoder angle, safety
                checks, then the control law. The HAL is the PC version
                (firmware/hal/sim/rw_hal_sim.c), fed by the simulator.

Both have the same interface as rwsim.controller.Controller, so
simulate_closed_loop() and the scenarios can't tell the difference.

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
FW = ROOT / "firmware"
INCLUDE_DIRS = [FW / "controller", FW / "app", FW / "hal"]
SOURCES = [FW / "controller" / "rw_controller.c",
           FW / "app" / "rw_app.c",
           FW / "hal" / "sim" / "rw_hal_sim.c"]
HEADERS = [FW / "controller" / "rw_controller.h", FW / "app" / "rw_app.h",
           FW / "hal" / "rw_hal.h"]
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
    if _lib is not None:
        # Already loaded in this Python session. Windows locks a loaded DLL,
        # so it can't be overwritten; restart Python to pick up C changes.
        return out
    newest_src = max(f.stat().st_mtime for f in SOURCES + HEADERS)
    if out.exists() and out.stat().st_mtime >= newest_src and not force:
        return out
    cc = find_compiler()
    if cc is None:
        raise RuntimeError("No C compiler found (gcc, clang or cc). See firmware/README.md.")
    BUILD_DIR.mkdir(exist_ok=True)
    # -Wall -Wextra -Werror: firmware should compile with zero warnings.
    # -ffp-contract=off: don't fuse multiply-adds, so PC and ESP32 round the same way.
    cmd = [cc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
           *[f"-I{d}" for d in INCLUDE_DIRS],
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
        A = ctypes.POINTER(_App)
        lib.rw_app_init.argtypes = [A, ctypes.POINTER(_Config)]
        for name in ("rw_app_step", "rw_app_hold", "rw_app_damp", "rw_app_safe",
                     "rw_app_clear_fault"):
            getattr(lib, name).argtypes = [A]
        lib.rw_app_slew_to.argtypes = [A, f]
        lib.rw_sim_set_imu.argtypes = [f, f, ctypes.c_bool]
        lib.rw_sim_set_wheel_angle.argtypes = [f, ctypes.c_bool]
        lib.rw_sim_set_battery.argtypes = [f]
        lib.rw_sim_get_torque.restype = f
        lib.rw_sim_get_motor_on.restype = ctypes.c_bool
        lib.rw_app_sizeof.restype = ctypes.c_int
        if lib.rw_app_sizeof() != ctypes.sizeof(_App):
            raise RuntimeError("rw_app_t layout doesn't match the ctypes mirror")
        _lib = lib
    return _lib


class _App(ctypes.Structure):
    _fields_ = [("ctrl", _State), ("theta", ctypes.c_float), ("w_p", ctypes.c_float),
                ("Omega", ctypes.c_float), ("tau", ctypes.c_float),
                ("prev_wheel_angle", ctypes.c_float), ("have_prev_angle", ctypes.c_bool),
                ("imu_missed", ctypes.c_int), ("enc_missed", ctypes.c_int),
                ("fault", ctypes.c_int)]


FAULTS = {0: "NONE", 1: "LOW_BATTERY", 2: "IMU", 3: "ENCODER"}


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


class CApp:
    """The whole C flight application, driven through the PC version of the HAL.

    Same interface as Controller. update() plays the part of the hardware:
    it writes the IMU reading into the simulated HAL, turns the wheel speed
    into a 14-bit encoder angle (the AS5048A measures angle, not speed), runs
    one rw_app_step(), and returns the torque the app sent to the motor.

    The HAL is a single global in the C library, so use one CApp at a time.
    """

    def __init__(self, p, gains=None, rate_hz=200.0, slew_rate_max=1.0, battery_v=12.0):
        from rwsim.controller import Gains
        self._lib = load()
        g = gains or Gains()
        cfg = _Config(_Gains(g.Kp, g.Ki, g.Kd, g.Kd_damp), 1.0 / rate_hz,
                      slew_rate_max, p.tau_max, p.wheel_max_rad_s)
        self.p, self.g, self.dt = p, g, 1.0 / rate_hz
        self._counts = 2 ** p.encoder_bits
        self._wheel_angle = 0.0
        self.imu_ok = True
        self.encoder_ok = True
        self.battery_v = battery_v
        self._s = _App()
        self._lib.rw_sim_set_battery(battery_v)
        self._lib.rw_sim_set_imu(0.0, 0.0, True)
        self._lib.rw_sim_set_wheel_angle(0.0, True)
        self._lib.rw_app_init(ctypes.byref(self._s), ctypes.byref(cfg))

    mode = property(lambda self: _MODE_FROM_C[self._s.ctrl.mode])
    ref = property(lambda self: self._s.ctrl.ref)
    target = property(lambda self: self._s.ctrl.target)
    saturated = property(lambda self: self._s.ctrl.saturated)
    fault = property(lambda self: FAULTS[self._s.fault])
    motor_on = property(lambda self: self._lib.rw_sim_get_motor_on())

    # Commands act on the app's own latest IMU reading, like on the real board
    def hold(self, theta_now=None):
        self._lib.rw_app_hold(ctypes.byref(self._s))

    def slew_to(self, target, theta_now=None):
        self._lib.rw_app_slew_to(ctypes.byref(self._s), target)

    def set_mode(self, mode, theta_now=None):
        fn = {HOLD: "rw_app_hold", DAMP: "rw_app_damp", SAFE: "rw_app_safe"}[mode]
        getattr(self._lib, fn)(ctypes.byref(self._s))

    def clear_fault(self):
        self._lib.rw_app_clear_fault(ctypes.byref(self._s))

    def update(self, theta, w_p, Omega):
        lib = self._lib
        self._wheel_angle = (self._wheel_angle + Omega * self.dt) % (2 * 3.141592653589793)
        lsb = 2 * 3.141592653589793 / self._counts
        lib.rw_sim_set_imu(theta, w_p, self.imu_ok)
        lib.rw_sim_set_wheel_angle(round(self._wheel_angle / lsb) % self._counts * lsb,
                                   self.encoder_ok)
        lib.rw_sim_set_battery(self.battery_v)
        lib.rw_app_step(ctypes.byref(self._s))
        return lib.rw_sim_get_torque()
