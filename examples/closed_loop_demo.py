"""Closed-loop demo: hold, then a 90 degree slew, then a nudge.
Run from the repo root:  python examples/closed_loop_demo.py
Saves output/closed_loop.png and prints the step metrics."""
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib.pyplot as plt
from rwsim.params import Params
from rwsim.controller import Controller
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics

DEG = math.pi / 180
p = Params()
c = Controller(p)

# A "nudge" = a short disturbance torque pulse on the platform at t = 8 s
nudge = lambda t: 0.01 if 8.0 <= t < 8.1 else 0.0

log = simulate_closed_loop(
    c, p, t_end=14.0, disturbance_fn=nudge,
    commands=[(0.0, lambda c, x: c.hold(x[0])),
              (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))])

before_nudge = log["t"] < 8.0  # judge the slew on its own, before the nudge
m = step_metrics(log["t"][before_nudge], log["theta"][before_nudge], 0.0, 90 * DEG, t_step=1.0)
print(f"Slew 90 deg: rise {m['rise_time']:.2f} s, overshoot {m['overshoot_pct']:.1f} %, "
      f"settling (+/-2 deg) {m['settling_time']:.2f} s")

t = log["t"]
fig, ax = plt.subplots(4, 1, sharex=True, figsize=(8, 9))
ax[0].plot(t, log["ref"] / DEG, "--", label="reference")
ax[0].plot(t, log["theta"] / DEG, label="platform angle")
ax[0].set_ylabel("Angle (deg)")
ax[0].legend(loc="lower right")
ax[1].plot(t, log["w_p"])
ax[1].set_ylabel("Platform rate\n(rad/s)")
ax[2].plot(t, log["Omega"] * 60 / (2 * math.pi))
ax[2].axhline(p.wheel_max_rpm, color="grey", lw=0.8, ls=":")
ax[2].axhline(-p.wheel_max_rpm, color="grey", lw=0.8, ls=":")
ax[2].set_ylabel("Wheel speed\n(rpm)")
ax[3].plot(t, log["tau"] * 1000)
ax[3].set_ylabel("Motor torque\n(mN·m)")
ax[3].set_xlabel("Time (s)")
for a in ax:
    a.axvline(8.0, color="grey", lw=0.8, ls=":")
ax[0].annotate("nudge", (8.0, 20), xytext=(8.3, 20))
fig.suptitle("PID: 90° slew at t = 1 s, nudge at t = 8 s")
fig.tight_layout()

os.makedirs("output", exist_ok=True)  # not tracked by git; docs/ holds the README copies
fig.savefig("output/closed_loop.png", dpi=150)
print("Saved output/closed_loop.png")
plt.show()
