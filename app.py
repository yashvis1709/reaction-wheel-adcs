"""Interactive demo: tune the reaction wheel controller in your browser.

Run locally:   pip install streamlit   then   streamlit run app.py
Deploy free:   share.streamlit.io -> New app -> pick this repo, main, app.py
"""
import math
from dataclasses import replace

import numpy as np
import matplotlib.pyplot as plt
import streamlit as st

from rwsim.params import Params
from rwsim.controller import Controller, Gains
from rwsim.sensors import Sensors
from rwsim.sim import simulate_closed_loop
from rwsim.analysis import step_metrics

DEG = math.pi / 180
st.set_page_config(page_title="Reaction wheel ADCS sim", layout="wide")
st.title("Single-axis reaction wheel attitude control")
st.write("A platform hangs on a swivel. Spinning the flywheel one way turns the "
         "platform the other way. Tune the PID controller and see whether it meets "
         "the requirements: settle within ±2° in under 5 s, under 10% overshoot, "
         "wheel under 1200 rpm.")

with st.sidebar:
    st.header("Controller gains")
    Kp = st.slider("Kp (N·m/rad)", 0.0, 0.08, 0.0135, 0.0005, format="%.4f")
    Ki = st.slider("Ki (N·m/(rad·s))", 0.0, 0.03, 0.005, 0.0005, format="%.4f")
    Kd = st.slider("Kd (N·m·s/rad)", 0.0, 0.03, 0.0063, 0.0001, format="%.4f")
    st.header("Manoeuvre")
    angle = st.slider("Slew angle (deg)", 10, 180, 90, 5)
    slew_rate = st.slider("Max slew rate (deg/s)", 10, 180, 57, 1)
    nudge = st.checkbox("Nudge the platform at t = 8 s", value=True)
    st.header("Realism")
    noisy = st.checkbox("Noisy, delayed sensors", value=True)
    inertia_err = st.slider("True platform inertia vs model (%)", -40, 40, 0, 5)
    bias = st.slider("Gyro bias (rad/s)", -0.02, 0.02, 0.0, 0.001, format="%.3f")

nominal = Params()
plant = replace(nominal, I_p=nominal.I_p * (1 + inertia_err / 100), gyro_bias_rad_s=bias)
c = Controller(nominal, Gains(Kp=Kp, Ki=Ki, Kd=Kd), slew_rate_max=slew_rate * DEG)
sensors = Sensors(plant, c.dt, np.random.default_rng(0)) if noisy else None
target = angle * DEG
log = simulate_closed_loop(
    c, plant, t_end=14.0, sensors=sensors,
    disturbance_fn=(lambda t: 0.01 if 8.0 <= t < 8.1 else 0.0) if nudge else None,
    commands=[(0.0, lambda c, x: c.hold(x[0])),
              (1.0, lambda c, x: c.slew_to(target, x[0]))])

t = log["t"]
before = t < 8.0
m = step_metrics(t[before], log["theta"][before], 0.0, target, t_step=1.0)
wheel_rpm = float(np.max(np.abs(log["Omega"])) * 60 / (2 * math.pi))
settle_ok = not math.isnan(m["settling_time"]) and m["settling_time"] < 5.0

col = st.columns(3)
col[0].metric("Settling time (±2°)", "never" if math.isnan(m["settling_time"])
              else f"{m['settling_time']:.2f} s", "pass" if settle_ok else "fail",
              delta_color="normal" if settle_ok else "inverse")
col[1].metric("Overshoot", f"{m['overshoot_pct']:.1f} %",
              "pass" if m["overshoot_pct"] < 10 else "fail",
              delta_color="normal" if m["overshoot_pct"] < 10 else "inverse")
col[2].metric("Peak wheel speed", f"{wheel_rpm:.0f} rpm",
              "pass" if wheel_rpm < nominal.wheel_max_rpm else "fail",
              delta_color="normal" if wheel_rpm < nominal.wheel_max_rpm else "inverse")

fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 7))
ax[0].plot(t, log["ref"] / DEG, "--", color="grey", label="reference")
ax[0].plot(t, log["theta"] / DEG, color="tab:orange", label="platform")
ax[0].axhspan(angle - 2, angle + 2, color="tab:green", alpha=0.15)
ax[0].set_ylabel("Angle (deg)")
ax[0].legend(loc="lower right")
ax[1].plot(t, log["Omega"] * 60 / (2 * math.pi), color="tab:blue")
ax[1].axhline(nominal.wheel_max_rpm, color="grey", ls=":")
ax[1].axhline(-nominal.wheel_max_rpm, color="grey", ls=":")
ax[1].set_ylabel("Wheel (rpm)")
ax[2].plot(t, log["tau"] * 1000, color="tab:purple")
ax[2].set_ylabel("Motor torque (mN·m)")
ax[2].set_xlabel("Time (s)")
fig.tight_layout()
st.pyplot(fig)

st.caption("Source and write-up: github.com/yashvis1709/reaction-wheel-adcs")
