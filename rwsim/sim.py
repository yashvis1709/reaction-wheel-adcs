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


def simulate_closed_loop(controller, p: Params, t_end, dt=1e-3, state0=None,
                         disturbance_fn=None, commands=None, sensors=None):
    """Run the plant at dt with the controller at its own (slower) rate.

    With sensors=None the controller reads the TRUE state (ideal sensors).
    Pass a rwsim.sensors.Sensors to give it noisy, delayed measurements.
    The torque is held between controller updates.

    commands: optional list of (time, fn) where fn(controller, state) is called
    once when time is reached, e.g. (1.0, lambda c, x: c.slew_to(1.57, x[0])).

    Returns a dict of arrays: t, theta, w_p, Omega, tau, ref, mode.
    """
    n = int(round(t_end / dt))
    t = np.arange(n + 1) * dt
    states = np.zeros((n + 1, 3))
    taus = np.zeros(n + 1)
    refs = np.zeros(n + 1)
    modes = np.empty(n + 1, dtype=object)
    states[0] = np.zeros(3) if state0 is None else np.asarray(state0, dtype=float)

    ctrl_every = max(1, int(round(controller.dt / dt)))
    pending = sorted(commands or [], key=lambda c: c[0])
    tau = 0.0
    for k in range(n):
        while pending and t[k] >= pending[0][0] - 1e-12:
            pending.pop(0)[1](controller, states[k])
        if k % ctrl_every == 0:
            meas = states[k] if sensors is None else sensors.measure(states[k])
            tau = controller.update(*meas)
        tau_d = 0.0 if disturbance_fn is None else disturbance_fn(t[k])
        taus[k], refs[k], modes[k] = tau, controller.ref, controller.mode
        states[k + 1] = rk4_step(states[k], tau, p, dt, tau_d)
    taus[n], refs[n], modes[n] = tau, controller.ref, controller.mode
    return {"t": t, "theta": states[:, 0], "w_p": states[:, 1], "Omega": states[:, 2],
            "tau": taus, "ref": refs, "mode": modes}
