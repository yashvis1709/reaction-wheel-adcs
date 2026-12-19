"""Make an animated GIF: 90 degree slew, then a nudge.
Run from the repo root:  python examples/animate_demo.py   (about 30 s)
Saves output/demo.gif."""
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
from rwsim.params import Params
from rwsim.controller import Controller
from rwsim.sensors import Sensors
from rwsim.sim import simulate_closed_loop
from rwsim.animate import animate

DEG = math.pi / 180
p = Params()
c = Controller(p)
log = simulate_closed_loop(
    c, p, t_end=12.0, sensors=Sensors(p, c.dt, np.random.default_rng(0)),
    disturbance_fn=lambda t: 0.01 if 7.0 <= t < 7.1 else 0.0,
    commands=[(0.0, lambda c, x: c.hold(x[0])),
              (1.0, lambda c, x: c.slew_to(90 * DEG, x[0]))])

os.makedirs("output", exist_ok=True)
animate(log, "output/demo.gif", title="Reaction wheel: 90° slew at 1 s, nudge at 7 s")
print("Saved output/demo.gif")
