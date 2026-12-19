"""Sensor models: what the controller actually gets to see.

The controller never sees the true state. It sees:
  - IMU yaw angle: noisy, slowly drifting (no magnetometer), delayed
  - IMU gyro rate: noisy, possibly biased, delayed
  - wheel speed: from a 14-bit encoder, differenced at the control rate,
    so it is quantized to (one encoder count) / (control period)
"""
import math
from collections import deque
import numpy as np


class Sensors:
    def __init__(self, p, dt_ctrl, rng=None):
        self.p = p
        self.dt = dt_ctrl
        self.rng = rng if rng is not None else np.random.default_rng()
        self.t = 0.0
        delay_steps = int(round(p.sensor_delay_s / dt_ctrl))
        self.buffer = deque(maxlen=delay_steps + 1)
        counts = 2 ** p.encoder_bits
        self.speed_lsb = (2 * math.pi / counts) / dt_ctrl  # rad/s per count

    def measure(self, state):
        """Call once per control period with the TRUE state.
        Returns (theta_meas, w_meas, Omega_meas) as the controller sees them."""
        p, r = self.p, self.rng
        theta, w_p, Omega = state
        drift = math.radians(p.imu_yaw_drift_deg_per_min) / 60.0 * self.t
        theta_m = theta + drift + r.normal(0.0, math.radians(p.imu_angle_noise_deg))
        w_m = w_p + p.gyro_bias_rad_s + r.normal(0.0, p.gyro_noise_rad_s)
        Omega_m = round(Omega / self.speed_lsb) * self.speed_lsb
        self.buffer.append((theta_m, w_m, Omega_m))
        self.t += self.dt
        return self.buffer[0]  # oldest sample = delayed by sensor_delay_s
