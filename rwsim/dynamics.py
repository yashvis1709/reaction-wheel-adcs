"""Equations of motion for a single-axis reaction wheel on a free-spinning platform.

Two rigid bodies spin about the same vertical (yaw) axis:
  - the platform (plate + electronics + motor stator), inertia I_p
  - the flywheel (motor rotor + wheel), inertia I_w about its spin axis

The motor applies torque +tau to the wheel and, by Newton's third law,
-tau to the platform. The swivel adds viscous friction -c*w_p on the platform,
a constant dry (Coulomb) friction opposes its motion,
and tau_d is any external disturbance torque on the platform.

Newton's second law for rotation on each body (absolute rates):
    platform:  I_p * w_p_dot             = -tau - c*w_p + tau_d
    wheel:     I_w * (w_p_dot + Omega_dot) = +tau

Omega is the wheel speed RELATIVE to the platform, because that is what the
motor's encoder measures and what the motor's speed limit applies to.
"""
import numpy as np
from rwsim.params import Params


def derivatives(state, tau, p: Params, tau_d=0.0):
    """state = [theta, w_p, Omega]
    theta: platform angle (rad), w_p: platform rate (rad/s),
    Omega: wheel speed relative to platform (rad/s)
    tau: motor torque on the wheel (N*m), tau_d: disturbance on platform (N*m)
    Returns d(state)/dt as a numpy array."""
    theta, w_p, Omega = state

    # Platform: motor reaction (-tau), swivel friction, disturbance.
    # Dry friction is smoothed with tanh near zero speed so the integrator
    # doesn't chatter (a standard modelling trick).
    friction = p.c_friction * w_p + p.coulomb_friction * np.tanh(w_p / 1e-3)
    w_p_dot = (-tau - friction + tau_d) / p.I_p
    # Wheel: absolute acceleration is tau / I_w; subtract the platform's
    # acceleration to get the acceleration relative to the platform
    Omega_dot = tau / p.I_w - w_p_dot
    # Angle changes at the platform's rate
    theta_dot = w_p

    return np.array([theta_dot, w_p_dot, Omega_dot])


def angular_momentum(state, p: Params):
    """Total angular momentum about the yaw axis (N*m*s).
    Platform spins at w_p; the wheel's absolute speed is w_p + Omega.
    Works for one state [theta, w_p, Omega] or an (N, 3) array of states."""
    s = np.asarray(state)
    w_p = s[..., 1]
    Omega = s[..., 2]
    return p.I_p * w_p + p.I_w * (w_p + Omega)
