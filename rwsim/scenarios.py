"""Standard test scenarios and the Monte Carlo study.

Each scenario builds a fresh controller, runs the closed-loop sim and returns
the log plus the metrics needed to check a requirement.
"""
import math
from dataclasses import replace
import numpy as np

from rwsim.params import Params
from rwsim.controller import Controller, Gains
from rwsim.sensors import Sensors
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics

DEG = math.pi / 180


def slew(plant=None, ctrl_params=None, gains=None, angle=90 * DEG, t_end=10.0,
         noisy=True, seed=0):
    """RW-02: hold, then slew by `angle` at t = 1 s.
    plant: the 'true' parameters the physics uses.
    ctrl_params: what the controller believes (nominal). Using different values
    for the two is how we test robustness to model error."""
    plant = plant or Params()
    ctrl_params = ctrl_params or Params()
    c = Controller(ctrl_params, gains)
    sensors = Sensors(plant, c.dt, np.random.default_rng(seed)) if noisy else None
    log = simulate_closed_loop(
        c, plant, t_end=t_end, sensors=sensors,
        commands=[(0.0, lambda c, x: c.hold(x[0])),
                  (1.0, lambda c, x: c.slew_to(angle, x[0]))])
    m = step_metrics(log["t"], log["theta"], 0.0, angle, t_step=1.0)
    m["wheel_max_rpm"] = float(np.max(np.abs(log["Omega"])) * 60 / (2 * math.pi))
    return log, m


def nudge(plant=None, rate=0.5, t_end=10.0, noisy=True, seed=0):
    """RW-01: holding at 0 when the platform is knocked to `rate` rad/s."""
    plant = plant or Params()
    c = Controller(Params())
    c.hold(0.0)
    sensors = Sensors(plant, c.dt, np.random.default_rng(seed)) if noisy else None
    log = simulate_closed_loop(c, plant, t_end=t_end, state0=[0.0, rate, 0.0],
                               sensors=sensors)
    err = np.abs(log["theta"])
    out = np.nonzero(err > 2 * DEG)[0]
    settle = 0.0 if len(out) == 0 else (math.nan if out[-1] == len(err) - 1
                                        else log["t"][out[-1] + 1])
    return log, {"settling_time": settle, "final_error": err[-1]}


def steady_disturbance(torque=0.002, t_end=20.0, noisy=False):
    """A constant push on the platform (like a cable pulling, or solar pressure
    on a real satellite). The wheel absorbs it by speeding up until it hits its
    speed limit, after which pointing is lost. Fixing that needs momentum
    dumping, which a real spacecraft does with magnetorquers or thrusters."""
    plant = Params()
    c = Controller(plant)
    c.hold(0.0)
    sensors = Sensors(plant, c.dt, np.random.default_rng(0)) if noisy else None
    log = simulate_closed_loop(c, plant, t_end=t_end, sensors=sensors,
                               disturbance_fn=lambda t: torque if t >= 1.0 else 0.0)
    at_limit = np.abs(log["Omega"]) >= 0.999 * plant.wheel_max_rad_s
    t_sat = log["t"][np.argmax(at_limit)] if at_limit.any() else math.nan
    return log, {"t_saturated": t_sat}


def monte_carlo(n=100, inertia_spread=0.2, bias_max=0.01, seed=1, gains=None):
    """RW-04: run the slew n times with random model error and sensor bias.

    Each run draws the true platform and wheel inertia uniformly within
    +/- inertia_spread of nominal, and a gyro bias uniformly in +/- bias_max
    rad/s. The controller always uses the nominal values.
    Returns a list of dicts: the draws, the metrics and pass/fail.
    """
    rng = np.random.default_rng(seed)
    nominal = Params()
    results = []
    for i in range(n):
        plant = replace(nominal,
                        I_p=nominal.I_p * rng.uniform(1 - inertia_spread, 1 + inertia_spread),
                        I_w=nominal.I_w * rng.uniform(1 - inertia_spread, 1 + inertia_spread),
                        gyro_bias_rad_s=rng.uniform(-bias_max, bias_max))
        log, m = slew(plant=plant, ctrl_params=nominal, gains=gains, seed=int(rng.integers(1e9)))
        passed = (m["settling_time"] < 5.0 and m["overshoot_pct"] < 10.0
                  and m["wheel_max_rpm"] < nominal.wheel_max_rpm)
        results.append({"I_p": plant.I_p, "I_w": plant.I_w,
                        "gyro_bias": plant.gyro_bias_rad_s, **m,
                        "passed": bool(passed), "t": log["t"], "theta": log["theta"]})
    return results
