from dataclasses import dataclass
import math

@dataclass
class Params:
    # Inertias (kg*m^2), estimates from the plan's sizing table
    I_p: float = 1.5e-3   # platform about yaw
    I_w: float = 1.7e-4   # flywheel about its spin axis
    # Motor (GM3506 datasheet, iFlight)
    tau_max: float = 0.06               # N*m, max torque
    wheel_max_rpm: float = 1200.0       # software speed limit
    # Environment
    c_friction: float = 0.0             # N*m*s/rad, swivel viscous friction (0 for now)
    coulomb_friction: float = 0.0       # N*m, swivel dry friction (constant, opposes motion)

    # Sensors (estimates; replace with datasheet / measured values)
    # BNO085 game rotation vector: no magnetometer, so yaw drifts slowly
    imu_angle_noise_deg: float = 0.1    # 1-sigma noise on yaw
    imu_yaw_drift_deg_per_min: float = 0.5
    gyro_noise_rad_s: float = 0.002     # 1-sigma noise on yaw rate
    gyro_bias_rad_s: float = 0.0        # constant bias (Monte Carlo varies this)
    sensor_delay_s: float = 0.01        # IMU fusion + bus latency
    # AS5048A magnetic encoder: 14-bit angle -> wheel speed by differencing
    encoder_bits: int = 14

    @property
    def wheel_max_rad_s(self) -> float:
        return self.wheel_max_rpm * 2 * math.pi / 60
