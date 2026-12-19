"""Wheel saturation under a constant disturbance.
Run from the repo root:  python examples/saturation_demo.py
Saves output/saturation.png."""
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib.pyplot as plt
from rwsim.params import Params
from rwsim.scenarios import steady_disturbance

DEG = math.pi / 180
p = Params()
log, m = steady_disturbance(torque=0.002, t_end=20.0, noisy=True)
print(f"Wheel hit its {p.wheel_max_rpm:.0f} rpm limit at t = {m['t_saturated']:.1f} s")

t = log["t"]
fig, ax = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
ax[0].plot(t, log["theta"] / DEG)
ax[0].set_ylabel("Platform angle (deg)")
ax[1].plot(t, log["Omega"] * 60 / (2 * math.pi))
ax[1].axhline(p.wheel_max_rpm, color="grey", lw=0.8, ls=":")
ax[1].axhline(-p.wheel_max_rpm, color="grey", lw=0.8, ls=":")
ax[1].set_ylabel("Wheel speed (rpm)")
ax[1].set_xlabel("Time (s)")
for a in ax:
    a.axvline(m["t_saturated"], color="tab:red", lw=0.8, ls="--")
ax[0].annotate("wheel saturates,\npointing is lost", (m["t_saturated"], 0),
               xytext=(m["t_saturated"] + 0.5, 0.25 * ax[0].get_ylim()[1] + 1))
fig.suptitle("Constant 2 mN·m disturbance: the wheel absorbs it until it hits its speed limit")
fig.tight_layout()
os.makedirs("output", exist_ok=True)  # not tracked by git; docs/ holds the README copies
fig.savefig("output/saturation.png", dpi=150)
print("Saved output/saturation.png")
plt.show()
