"""Software-in-the-loop tests of the whole C flight application.

The app reads sensors through the HAL, works out wheel speed from the encoder
angle, runs the safety checks and the controller, and commands the motor.
Here the HAL is the PC version, fed by the simulator.
Skipped if there is no C compiler on this machine.
"""
import math
import numpy as np
import pytest

from rwsim.params import Params
from rwsim.controller import HOLD, SAFE, SLEW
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


def _slew(app, p, sensors=None, t_end=10.0):
    return simulate_closed_loop(
        app, p, t_end=t_end, sensors=sensors,
        commands=[(0.0, lambda c, x: c.hold(x[0])),
                  (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))])


def test_starts_safe_with_motor_off():
    app = c_controller.CApp(Params())
    assert app.mode == SAFE
    assert app.update(0.5, 0.0, 0.0) == 0.0
    assert not app.motor_on


def test_wheel_speed_from_encoder_angle():
    """The app gets wheel speed by differencing the encoder angle, including
    across the 2*pi -> 0 wrap, to within one encoder count per period."""
    p = Params()
    app = c_controller.CApp(p)
    one_count = (2 * math.pi / 2 ** p.encoder_bits) / app.dt
    app.update(0.0, 0.0, 0.0)  # first reading: nothing to difference against yet
    for Omega in (50.0, -80.0):
        for _ in range(300):  # several wheel revolutions
            app.update(0.0, 0.0, Omega)
            assert app._s.Omega == pytest.approx(Omega, abs=one_count)


def test_sil_app_requirement_slew_90_deg():
    """RW-02 with the whole C app in the loop and noisy sensors."""
    p = Params(gyro_bias_rad_s=0.002)
    app = c_controller.CApp(p)
    log = _slew(app, p, sensors=Sensors(p, app.dt, np.random.default_rng(0)))
    m = step_metrics(log["t"], log["theta"], 0.0, 90 * DEG, t_step=1.0)
    assert m["settling_time"] < 5.0
    assert m["overshoot_pct"] < 10.0
    assert np.max(np.abs(log["Omega"])) * 60 / (2 * math.pi) < p.wheel_max_rpm
    assert app.mode == HOLD and app.fault == "NONE"


def test_low_battery_forces_safe_and_latches():
    p = Params()
    app = c_controller.CApp(p)
    app.hold()
    app.update(0.0, 0.0, 0.0)
    assert app.mode == HOLD and app.motor_on
    app.battery_v = 8.5
    assert app.update(0.3, 0.0, 0.0) == 0.0
    assert app.mode == SAFE and app.fault == "LOW_BATTERY" and not app.motor_on
    app.battery_v = 12.0
    app.hold()  # refused while the fault is latched
    app.update(0.3, 0.0, 0.0)
    assert app.mode == SAFE
    app.clear_fault()
    app.hold()
    app.update(0.3, 0.0, 0.0)
    assert app.mode == HOLD


@pytest.mark.parametrize("sensor", ["imu_ok", "encoder_ok"])
def test_lost_sensor_forces_safe_after_5_cycles(sensor):
    p = Params()
    app = c_controller.CApp(p)
    app.slew_to(1.0)
    app.update(0.0, 0.0, 0.0)
    assert app.mode == SLEW
    setattr(app, sensor, False)
    for _ in range(4):  # 4 missed cycles: keeps going on the last reading
        app.update(0.0, 0.0, 0.0)
        assert app.mode != SAFE
    app.update(0.0, 0.0, 0.0)  # 5th missed cycle
    assert app.mode == SAFE
    assert app.fault == ("IMU" if sensor == "imu_ok" else "ENCODER")


def test_sensor_dropout_mid_slew_stops_the_wheel_safely():
    """Lose the IMU halfway through a slew: the motor must switch off."""
    p = Params()
    app = c_controller.CApp(p)
    drop = lambda c, x: setattr(c, "imu_ok", False)
    log = simulate_closed_loop(
        app, p, t_end=4.0,
        commands=[(0.0, lambda c, x: c.hold(x[0])),
                  (0.5, lambda c, x: c.slew_to(90 * DEG, x[0])),
                  (1.5, drop)])
    after = log["t"] > 1.5 + 6 * app.dt
    assert np.all(log["tau"][after] == 0.0)
    assert app.fault == "IMU"
