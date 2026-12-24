# reaction-wheel-adcs
[![tests](https://github.com/yashvis1709/reaction-wheel-adcs/actions/workflows/tests.yml/badge.svg)](https://github.com/yashvis1709/reaction-wheel-adcs/actions/workflows/tests.yml) [![firmware](https://github.com/yashvis1709/reaction-wheel-adcs/actions/workflows/firmware.yml/badge.svg)](https://github.com/yashvis1709/reaction-wheel-adcs/actions/workflows/firmware.yml)

Single-axis reaction wheel attitude control testbed: Python simulation, PID/LQR control, and later a custom PCB and FEA.

![Animation: the platform slews 90 degrees and recovers from a nudge](docs/demo.gif)

A platform hangs from a swivel. Spinning the flywheel one way turns the platform the other way, the same way most satellites point themselves. This repo simulates that system and its attitude controller, with realistic sensors, verified physics and a Monte Carlo robustness study. Requirements and how each is verified: [docs/requirements.md](docs/requirements.md).

**[▶ Try the live demo](https://reaction-wheel-adcs.streamlit.app/)**: tune the controller gains in your browser and watch the response. (If it's asleep, click the wake-up button and give it a minute.) To run it locally: `streamlit run app.py`.

## Quickstart (Windows, PowerShell)
```
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
python examples/open_loop_demo.py
python examples/closed_loop_demo.py
python examples/saturation_demo.py
python examples/monte_carlo_demo.py
python examples/animate_demo.py
python examples/sil_demo.py    # needs a C compiler, see firmware/README.md
streamlit run app.py
```

## Layout
- `rwsim/params.py`: every physical parameter, with its source
- `rwsim/dynamics.py`: equations of motion and total angular momentum
- `rwsim/sim.py`: fixed-step RK4 simulation loop, open and closed loop
- `rwsim/controller.py`: PID attitude controller with torque and wheel-speed limits, anti-windup, and SAFE/DAMP/HOLD/SLEW modes
- `rwsim/analysis.py`: step-response metrics (rise, overshoot, settling)
- `rwsim/sensors.py`: IMU noise, bias, yaw drift and delay; 14-bit encoder speed quantization
- `rwsim/scenarios.py`: slew, nudge, steady-disturbance and Monte Carlo scenarios
- `rwsim/animate.py`: top-down animation with live plots, saved as a GIF
- `rwsim/c_controller.py`: runs the C firmware controller inside the simulator (software-in-the-loop)
- `firmware/`: flight software in C for the ESP32-S3 (controller, application with safety checks, hardware layer, ESP-IDF project), see [firmware/README.md](firmware/README.md)
- `docs/pcb/design.md`: flight controller PCB spec (ESP32-S3, DRV8313 motor driver, power, pin map)
- `app.py`: interactive Streamlit demo
- `tests/`: verification tests (hand-calculated values, momentum conservation)
- `examples/`: runnable demos

## Results so far (simulation)
| Requirement | Result |
| --- | --- |
| RW-01 hold: back within ±2° after a 0.5 rad/s nudge in < 5 s | 0.85 s with noisy sensors |
| RW-02 slew: 90° in < 5 s, < 10% overshoot, wheel < 1200 rpm | 3.5 s, 4.9%, 140 rpm max |
| RW-04 robustness: RW-02 across 100 Monte Carlo runs (±20% inertia, random gyro bias) | 100/100 pass, worst 3.66 s and 6.4% |
| Physics check: momentum conserved to 0.01% over 60 s | Pass |
| Software-in-the-loop: C firmware controller matches Python and meets RW-01/RW-02 | Pass, max difference 5e-5° |
| Software-in-the-loop: whole C flight app meets RW-02 and goes SAFE on low battery or a lost sensor | Pass |

Known limitation: a steady 2 mN·m disturbance saturates the wheel after about 11 s and pointing is lost. Fixing that needs momentum dumping (planned for v4).
