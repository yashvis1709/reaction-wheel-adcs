"""Software-in-the-loop demo: the C firmware controller flying the simulator.
Run from the repo root:  python examples/sil_demo.py
Needs a C compiler (see firmware/README.md). Saves output/sil_compare.png."""
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib.pyplot as plt
import numpy as np
from rwsim.params import Params
from rwsim.controller import Controller
from rwsim.c_controller import CController
from rwsim.sensors import Sensors
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics

DEG = math.pi / 180
p = Params(gyro_bias_rad_s=0.002)
nudge = lambda t: 0.01 if 8.0 <= t < 8.1 else 0.0
cmds = [(0.0, lambda c, x: c.hold(x[0])),
        (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))]

logs = {}
for name, ctrl in [("Python (double)", Controller(p)), ("C firmware (float)", CController(p))]:
    # Same random seed, so both controllers see exactly the same sensor noise
    sensors = Sensors(p, ctrl.dt, np.random.default_rng(0))
    logs[name] = simulate_closed_loop(ctrl, p, t_end=14.0, disturbance_fn=nudge,
                                      commands=cmds, sensors=sensors)
    before = logs[name]["t"] < 8.0
    m = step_metrics(logs[name]["t"][before], logs[name]["theta"][before], 0.0, 90 * DEG, t_step=1.0)
    print(f"{name:20s} settling {m['settling_time']:.2f} s, overshoot {m['overshoot_pct']:.1f} %")

lp, lc = logs.values()
diff = (lc["theta"] - lp["theta"]) / DEG
print(f"Largest angle difference between the two: {np.max(np.abs(diff)):.2e} deg")

t = lp["t"]
fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 7))
for name, log in logs.items():
    ax[0].plot(t, log["theta"] / DEG, label=name, ls="--" if "C" in name else "-")
    ax[1].plot(t, log["tau"] * 1000, ls="--" if "C" in name else "-")
ax[0].set_ylabel("Platform angle (deg)")
ax[0].legend(loc="lower right")
ax[1].set_ylabel("Motor torque (mN·m)")
ax[2].plot(t, diff)
ax[2].set_ylabel("C minus Python\n(deg)")
ax[2].set_xlabel("Time (s)")
fig.suptitle("Software-in-the-loop: C firmware controller vs Python reference\n"
             "(90° slew at 1 s, nudge at 8 s, noisy sensors)")
fig.tight_layout()
os.makedirs("output", exist_ok=True)
fig.savefig("output/sil_compare.png", dpi=150)
print("Saved output/sil_compare.png")
if "--no-show" not in sys.argv:
    plt.show()
