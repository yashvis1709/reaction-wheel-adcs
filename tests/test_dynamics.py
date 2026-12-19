import numpy as np
import pytest

from rwsim.params import Params
from rwsim.dynamics import derivatives, angular_momentum
from rwsim.sim import simulate


def test_known_values():
    """Hand calculation: tau = 0.01 N*m from rest.
    w_p_dot = -0.01 / 1.5e-3 = -6.667 rad/s^2
    Omega_dot = 0.01 / 1.7e-4 + 6.667 = 65.49 rad/s^2"""
    d = derivatives([0.0, 0.0, 0.0], 0.01, Params())
    assert d[0] == pytest.approx(0.0)
    assert d[1] == pytest.approx(-6.6667, rel=1e-4)
    assert d[2] == pytest.approx(65.4902, rel=1e-4)


def test_wheel_and_platform_turn_opposite_ways():
    p = Params()
    t, s, _ = simulate(lambda t, x: 0.005, p, t_end=1.0)
    assert s[-1, 1] < 0  # platform rate negative
    assert s[-1, 2] > 0  # wheel speed positive


def test_momentum_conserved_without_friction():
    """With no friction or disturbance, total angular momentum never changes,
    whatever the motor does. Start with the wheel already spinning so H != 0."""
    p = Params(c_friction=0.0)
    torque = lambda t, x: 0.01 if t < 2.0 else 0.0
    t, s, _ = simulate(torque, p, t_end=60.0, dt=1e-3, state0=[0.0, 0.0, 50.0])
    H = angular_momentum(s, p)
    assert np.max(np.abs(H - H[0])) / abs(H[0]) < 1e-4  # within 0.01%


def test_friction_removes_momentum():
    p = Params(c_friction=1e-4)
    t, s, _ = simulate(lambda t, x: 0.0, p, t_end=10.0, state0=[0.0, 1.0, 0.0])
    assert abs(s[-1, 1]) < 1.0  # platform has slowed down
