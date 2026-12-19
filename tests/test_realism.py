import math
import numpy as np
import pytest

from rwsim.params import Params
from rwsim.sensors import Sensors
from rwsim.sim import simulate
from rwsim.scenarios import slew, nudge, steady_disturbance, monte_carlo

DEG = math.pi / 180


def test_sensor_delay():
    p = Params(sensor_delay_s=0.01, imu_angle_noise_deg=0, gyro_noise_rad_s=0,
               imu_yaw_drift_deg_per_min=0)
    s = Sensors(p, dt_ctrl=0.005)  # 10 ms delay = 2 control periods
    outs = [s.measure([float(k), 0.0, 0.0])[0] for k in range(5)]
    assert outs == [0.0, 0.0, 0.0, 1.0, 2.0]


def test_encoder_quantization():
    p = Params()
    s = Sensors(p, dt_ctrl=0.005)
    lsb = (2 * math.pi / 2 ** 14) / 0.005
    _, _, Om = s.measure([0.0, 0.0, 10.03])
    assert Om / lsb == pytest.approx(round(Om / lsb))
    assert abs(Om - 10.03) <= lsb / 2


def test_coulomb_friction_stops_platform():
    p = Params(coulomb_friction=1e-4)
    t, s, _ = simulate(lambda t, x: 0.0, p, t_end=5.0, state0=[0.0, 0.2, 0.0])
    assert abs(s[-1, 1]) < 0.01


def test_requirement_slew_with_noisy_sensors():
    _, m = slew(noisy=True)
    assert m["settling_time"] < 5.0
    assert m["overshoot_pct"] < 10.0


def test_requirement_nudge_with_noisy_sensors():
    _, m = nudge(noisy=True)
    assert m["settling_time"] < 5.0


def test_steady_disturbance_saturates_wheel():
    """Expected limitation: a constant 2 mN*m push fills the wheel in ~10.7 s.
    Hand calc: wheel accel ~ tau_d / I_w = 11.8 rad/s^2, limit 125.7 rad/s."""
    log, m = steady_disturbance(torque=0.002, t_end=20.0)
    assert 10.0 < m["t_saturated"] < 13.0
    assert abs(log["theta"][-1]) > 5 * DEG  # pointing lost after saturation


def test_requirement_monte_carlo_quick():
    """RW-04 (quick version, 20 runs). examples/monte_carlo_demo.py runs 100."""
    results = monte_carlo(n=20)
    assert all(r["passed"] for r in results)
