"""Software-in-the-loop tests: the C firmware controller vs the Python one.

1. Same inputs -> same torque, step by step (to float precision).
2. The C controller, closed around the simulator, meets the same requirements.
Skipped if there is no C compiler on this machine.
"""
import math
import numpy as np
import pytest

from rwsim.params import Params
from rwsim.controller import Controller, Gains, DAMP, HOLD, wrap_angle
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics
from rwsim.sensors import Sensors
from rwsim import c_controller

pytestmark = pytest.mark.skipif(c_controller.find_compiler() is None,
                                reason="no C compiler found")

DEG = math.pi / 180


@pytest.fixture(scope="module", autouse=True)
def built():
    c_controller.build(force=True)


def test_wrap_angle_matches_python():
    lib = c_controller.load()
    for a in np.linspace(-20, 20, 401):
        assert lib.rw_wrap_angle(a) == pytest.approx(wrap_angle(a), abs=1e-5)


def test_default_config_matches_params():
    p, g = Params(), Gains()
    cfg = c_controller.load().rw_default_config()
    assert cfg.tau_max == pytest.approx(p.tau_max)
    assert cfg.wheel_max_rad_s == pytest.approx(p.wheel_max_rad_s)
    assert cfg.dt == pytest.approx(1 / 200)
    for name in ("Kp", "Ki", "Kd", "Kd_damp"):
        assert getattr(cfg.gains, name) == pytest.approx(getattr(g, name))


def test_same_torque_for_random_inputs():
    """Feed both controllers the same random measurements and commands."""
    p = Params()
    rng = np.random.default_rng(1)
    py, c = Controller(p), c_controller.CController(p)
    for k in range(5000):
        if k % 500 == 0:  # change command every 2.5 s of controller time
            choice = rng.integers(4)
            theta_now = float(rng.uniform(-3, 3))
            if choice == 0:
                py.hold(theta_now); c.hold(theta_now)
            elif choice == 1:
                py.set_mode(DAMP, theta_now); c.set_mode(DAMP, theta_now)
            else:
                tgt = float(rng.uniform(-4, 4))
                py.slew_to(tgt, theta_now); c.slew_to(tgt, theta_now)
        theta, w_p = rng.normal(0, 1.5), rng.normal(0, 0.5)
        Omega = rng.normal(0, 1.2 * p.wheel_max_rad_s)
        assert c.update(theta, w_p, Omega) == pytest.approx(
            py.update(theta, w_p, Omega), rel=1e-4, abs=1e-6)
        assert c.mode == py.mode
        assert c.saturated == py.saturated


def _slew(ctrl, p, sensors=None):
    return simulate_closed_loop(
        ctrl, p, t_end=10.0, sensors=sensors,
        commands=[(0.0, lambda c, x: c.hold(x[0])),
                  (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))])


def test_sil_slew_matches_python():
    """Whole closed-loop runs agree: float vs double makes < 0.01 deg difference."""
    p = Params()
    log_py = _slew(Controller(p), p)
    log_c = _slew(c_controller.CController(p), p)
    assert np.max(np.abs(log_c["theta"] - log_py["theta"])) < 0.01 * DEG
    assert list(log_c["mode"]) == list(log_py["mode"])


def test_sil_requirement_slew_90_deg_noisy_sensors():
    """RW-02 with the C controller and noisy, delayed sensors."""
    p = Params(gyro_bias_rad_s=0.002)
    c = c_controller.CController(p)
    log = _slew(c, p, sensors=Sensors(p, c.dt, np.random.default_rng(0)))
    m = step_metrics(log["t"], log["theta"], 0.0, 90 * DEG, t_step=1.0)
    wheel_rpm = np.max(np.abs(log["Omega"])) * 60 / (2 * math.pi)
    assert m["settling_time"] < 5.0
    assert m["overshoot_pct"] < 10.0
    assert wheel_rpm < p.wheel_max_rpm
    assert log["mode"][-1] == HOLD


def test_sil_requirement_hold_after_nudge():
    """RW-01 with the C controller."""
    p = Params()
    c = c_controller.CController(p)
    c.hold(0.0)
    log = simulate_closed_loop(c, p, t_end=10.0, state0=[0.0, 0.5, 0.0])
    err = np.abs(log["theta"])
    assert log["t"][np.nonzero(err > 2 * DEG)[0][-1] + 1] < 5.0
