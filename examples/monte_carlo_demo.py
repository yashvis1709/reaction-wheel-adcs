"""Monte Carlo robustness study (RW-04): 100 slews with random model error.
Each run: true inertias within +/-20% of nominal, gyro bias within +/-0.01 rad/s,
fresh sensor noise. The controller always uses the nominal values.
Run from the repo root:  python examples/monte_carlo_demo.py   (about 15 s)
Saves output/monte_carlo.png."""
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import matplotlib.pyplot as plt
from rwsim.scenarios import monte_carlo

DEG = math.pi / 180
N = 100
results = monte_carlo(n=N)
n_pass = sum(r["passed"] for r in results)
settle = np.array([r["settling_time"] for r in results])
over = np.array([r["overshoot_pct"] for r in results])
print(f"{n_pass}/{N} runs meet RW-02 (settle < 5 s, overshoot < 10 %, wheel < 1200 rpm)")
print(f"Settling time: mean {settle.mean():.2f} s, worst {settle.max():.2f} s")
print(f"Overshoot:     mean {over.mean():.1f} %, worst {over.max():.1f} %")

fig, ax = plt.subplots(1, 3, figsize=(13, 4))
for r in results:
    ax[0].plot(r["t"], r["theta"] / DEG, color="tab:blue", alpha=0.15, lw=0.8)
ax[0].axhspan(88, 92, color="tab:green", alpha=0.15, label="±2° band")
ax[0].set_xlabel("Time (s)")
ax[0].set_ylabel("Platform angle (deg)")
ax[0].set_title(f"{N} slews to 90°")
ax[0].legend(loc="lower right")
ax[1].hist(settle, bins=15, color="tab:blue")
ax[1].axvline(5.0, color="tab:red", ls="--", label="requirement")
ax[1].set_xlabel("Settling time (s)")
ax[1].set_ylabel("Runs")
ax[1].legend()
ax[2].hist(over, bins=15, color="tab:blue")
ax[2].axvline(10.0, color="tab:red", ls="--", label="requirement")
ax[2].set_xlabel("Overshoot (%)")
ax[2].legend()
fig.suptitle(f"Monte Carlo: ±20% inertia error, random gyro bias. {n_pass}/{N} pass")
fig.tight_layout()
os.makedirs("output", exist_ok=True)  # not tracked by git; docs/ holds the README copies
fig.savefig("output/monte_carlo.png", dpi=150)
print("Saved output/monte_carlo.png")
plt.show()
