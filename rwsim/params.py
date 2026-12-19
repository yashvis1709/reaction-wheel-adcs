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
    c_friction: float = 0.0             # N*m*s/rad, swivel friction (0 for now)

    @property
    def wheel_max_rad_s(self) -> float:
        return self.wheel_max_rpm * 2 * math.pi / 60