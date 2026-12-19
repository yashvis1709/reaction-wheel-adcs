import math
import numpy as np
import pytest

from rwsim.params import Params
from rwsim.controller import Controller, Gains, SAFE, DAMP, HOLD, wrap_angle
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics

DEG = math.pi / 180


def test_safe_mode_outputs_zero():
    c = Controller(Params())
    assert c.mode == SAFE
    assert c.update(1.0, 1.0, 0.0) == 0.0


def test_hold_at_target_outputs_zero():
    c = Controller(Params())
    c.hold(0.3)
    assert c.update(0.3, 0.0, 0.0) == pytest.approx(0.0)


def test_torque_is_clamped():
    p = Params()
    c = Controller(p)
    c.hold(0.0)
    tau = c.update(0.0, 20.0, 0.0)  # spinning fast
    assert abs(tau) == pytest.approx(p.tau_max)
    assert c.saturated


def test_wheel_speed_limit_blocks_torque():
    p = Params()
    c = Controller(p)
    c.hold(0.0)
    # Platform is past the target (theta > 0), so u < 0 and tau > 0, which
    # would spin an already-maxed (positive) wheel even faster
    tau = c.update(0.5, 0.0, p.wheel_max_rad_s + 1.0)
    assert tau == 0.0
    assert c.saturated


def test_wrap_angle_takes_short_way():
    assert wrap_angle(math.radians(350)) == pytest.approx(math.radians(-10))


def test_requirement_slew_90_deg():
    """RW-02: 90 deg slew settles within 5 s, < 10% overshoot, wheel < 1200 rpm."""
    p = Params()
    c = Controller(p)
    log = simulate_closed_loop(
        c, p, t_end=10.0,
        commands=[(0.0, lambda c, x: c.hold(x[0])),
                  (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))])
    m = step_metrics(log["t"], log["theta"], 0.0, 90 * DEG, t_step=1.0)
    wheel_rpm = np.max(np.abs(log["Omega"])) * 60 / (2 * math.pi)
    assert m["settling_time"] < 5.0
    assert m["overshoot_pct"] < 10.0
    assert wheel_rpm < p.wheel_max_rpm


def test_requirement_hold_after_nudge():
    """RW-01: after a 0.5 rad/s nudge, back within +/-2 deg in under 5 s."""
    p = Params()
    c = Controller(p)
    c.hold(0.0)
    log = simulate_closed_loop(c, p, t_end=10.0, state0=[0.0, 0.5, 0.0])
    err = np.abs(log["theta"])
    settled = log["t"][np.nonzero(err > 2 * DEG)[0][-1] + 1]
    assert settled < 5.0
    assert err[-1] < 0.1 * DEG


def test_damp_stops_rotation():
    p = Params()
    c = Controller(p)
    c.set_mode(DAMP)
    log = simulate_closed_loop(c, p, t_end=5.0, state0=[0.0, 2.0, 0.0])
    assert abs(log["w_p"][-1]) < 0.01
