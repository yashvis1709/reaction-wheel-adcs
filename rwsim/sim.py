"""Fixed-step simulation loop using 4th-order Runge-Kutta (RK4).

The motor torque is held constant across each step (a "zero-order hold"),
which is how a digital controller behaves: it computes a command, then the
command stays put until the next update.
"""
import numpy as np
from rwsim.dynamics import derivatives
from rwsim.params import Params


def rk4_step(state, tau, p: Params, dt, tau_d=0.0):
    """Advance the state by one step of length dt (s)."""
    k1 = derivatives(state, tau, p, tau_d)
    k2 = derivatives(state + 0.5 * dt * k1, tau, p, tau_d)
    k3 = derivatives(state + 0.5 * dt * k2, tau, p, tau_d)
    k4 = derivatives(state + dt * k3, tau, p, tau_d)
    return state + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(torque_fn, p: Params, t_end, dt=1e-3, state0=None, disturbance_fn=None):
    """Run a simulation.

    torque_fn(t, state) -> commanded motor torque (N*m). Clipped to +/- p.tau_max.
    disturbance_fn(t) -> disturbance torque on the platform (N*m), optional.
    state0: initial [theta, w_p, Omega], defaults to all zeros.

    Returns (t, states, taus): times (N,), states (N, 3), applied torques (N,).
    """
    n = int(round(t_end / dt))
    t = np.arange(n + 1) * dt
    states = np.zeros((n + 1, 3))
    taus = np.zeros(n + 1)
    states[0] = np.zeros(3) if state0 is None else np.asarray(state0, dtype=float)

    for k in range(n):
        tau = float(np.clip(torque_fn(t[k], states[k]), -p.tau_max, p.tau_max))
        tau_d = 0.0 if disturbance_fn is None else disturbance_fn(t[k])
        taus[k] = tau
        states[k + 1] = rk4_step(states[k], tau, p, dt, tau_d)
    taus[n] = taus[n - 1] if n > 0 else 0.0
    return t, states, taus
