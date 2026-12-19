"""Open-loop demo: spin the wheel up for 2 s, then coast.
Run from the repo root:  python examples/open_loop_demo.py
Saves output/open_loop.png and shows the plot."""
import math
import os
import sys
from pathlib import Path

# Let this script find the rwsim package when run from anywhere
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib.pyplot as plt

from rwsim.params import Params
from rwsim.dynamics import angular_momentum
from rwsim.sim import simulate

p = Params()
torque = lambda t, x: 0.005 if t < 2.0 else 0.0
t, s, taus = simulate(torque, p, t_end=6.0)

fig, ax = plt.subplots(4, 1, sharex=True, figsize=(8, 9))
ax[0].plot(t, taus * 1000)
ax[0].set_ylabel("Motor torque\n(mN·m)")
ax[1].plot(t, s[:, 1])
ax[1].set_ylabel("Platform rate\n(rad/s)")
ax[2].plot(t, s[:, 2] * 60 / (2 * math.pi))
ax[2].set_ylabel("Wheel speed\n(rpm)")
ax[3].plot(t, angular_momentum(s, p) * 1000)
ax[3].set_ylabel("Total momentum\n(mN·m·s)")
ax[3].set_ylim(-1, 1)  # stays at 0: momentum is conserved
ax[3].set_xlabel("Time (s)")
fig.suptitle("Wheel spins up one way, platform turns the other way")
fig.tight_layout()

os.makedirs("output", exist_ok=True)  # not tracked by git; docs/ holds the README copies
fig.savefig("output/open_loop.png", dpi=150)
print("Saved output/open_loop.png")
plt.show()
