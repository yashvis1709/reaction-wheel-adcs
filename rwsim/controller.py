"""Attitude controller for the single-axis reaction wheel.

This file contains NO physics. It only sees measurements (angle, rate, wheel
speed) and returns a motor torque command, exactly like firmware would.
That separation is what lets us swap in the C firmware version
(firmware/controller/, driven from rwsim/c_controller.py).

Sign convention: the controller decides the torque it wants ON THE PLATFORM, u.
The motor pushes the wheel with tau and the platform with -tau, so tau = -u.

Modes (a small state machine, like a real ADCS):
  SAFE - motor off (default at start)
  DAMP - stop the platform spinning (detumble), ignore the angle
  HOLD - hold the current target angle
  SLEW - move to a new target angle, with the reference ramped at a max rate
"""
import math
from dataclasses import dataclass

SAFE, DAMP, HOLD, SLEW = "SAFE", "DAMP", "HOLD", "SLEW"


def wrap_angle(a):
    """Wrap an angle to [-pi, pi) so the platform takes the short way round."""
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Gains:
    # Starting gains from the plan: wn = 3 rad/s, zeta = 0.7, I_p = 1.5e-3
    Kp: float = 0.0135      # N*m/rad
    Ki: float = 0.005       # N*m/(rad*s), removes the steady offset a gyro bias causes
                            # (Monte Carlo: max hold error 0.35 deg -> 0.08 deg)
    Kd: float = 0.0063      # N*m*s/rad
    Kd_damp: float = 0.006  # N*m*s/rad, rate gain used in DAMP mode


class Controller:
    def __init__(self, p, gains=None, rate_hz=200.0, slew_rate_max=1.0):
        self.p = p
        self.g = gains or Gains()
        self.dt = 1.0 / rate_hz
        self.slew_rate_max = slew_rate_max  # rad/s, how fast the reference moves in SLEW
        self.mode = SAFE
        self.target = 0.0      # final angle we want (rad)
        self.ref = 0.0         # current reference the PID tracks (rad)
        self.integral = 0.0
        self.saturated = False  # True when the torque or wheel speed limit was hit

    # ---- commands (what the laptop / a scenario would send) ----
    def set_mode(self, mode, theta_now=0.0):
        self.mode = mode
        self.integral = 0.0
        if mode in (HOLD, DAMP, SAFE):
            self.target = self.ref = theta_now

    def hold(self, theta_now):
        """Hold wherever the platform is right now."""
        self.set_mode(HOLD, theta_now)

    def slew_to(self, target, theta_now):
        """Turn to an absolute angle (rad)."""
        self.mode = SLEW
        self.integral = 0.0
        self.ref = theta_now
        self.target = target

    # ---- the control law, called once per control period ----
    def update(self, theta, w_p, Omega):
        """Measurements in: platform angle, platform rate, wheel speed (rad, rad/s).
        Returns the motor torque command tau (N*m)."""
        g, p = self.g, self.p
        self.saturated = False

        if self.mode == SAFE:
            return 0.0

        if self.mode == DAMP:
            u = -g.Kd_damp * w_p
        else:
            if self.mode == SLEW:
                # Move the reference toward the target at a limited rate
                # (when the target is within one step, land on it exactly)
                step = wrap_angle(self.target - self.ref)
                max_step = self.slew_rate_max * self.dt
                if abs(step) <= max_step:
                    self.ref = self.target
                    self.mode = HOLD  # arrived: switch to holding
                else:
                    self.ref += max(-max_step, min(max_step, step))
            e = wrap_angle(self.ref - theta)
            # PID with the derivative taken on the measured rate (no "kick"
            # when the reference jumps)
            u = g.Kp * e + g.Ki * self.integral - g.Kd * w_p

        tau = -u  # torque on the wheel

        # Limit 1: motor torque
        if abs(tau) > p.tau_max:
            tau = math.copysign(p.tau_max, tau)
            self.saturated = True
        # Limit 2: wheel speed. Don't push the wheel further past its limit.
        if abs(Omega) >= p.wheel_max_rad_s and tau * Omega > 0:
            tau = 0.0
            self.saturated = True

        # Anti-windup: only integrate while HOLDING and not saturated.
        # Integrating during a slew builds up error while the platform lags
        # the moving reference, which shows up as overshoot (see Monte Carlo).
        if self.mode == HOLD and not self.saturated:
            self.integral += wrap_angle(self.ref - theta) * self.dt

        return tau
