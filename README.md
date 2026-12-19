# reaction-wheel-adcs
Single-axis reaction wheel attitude control testbed: Python simulation, PID/LQR control, and later a custom PCB and FEA.

## Quickstart (Windows, PowerShell)
```
py -m venv .venv
.venv\Scripts\activate
pip install numpy scipy matplotlib pytest
pytest
python examples/open_loop_demo.py
python examples/closed_loop_demo.py
python examples/saturation_demo.py
python examples/monte_carlo_demo.py
```

## Layout
- `rwsim/params.py`: every physical parameter, with its source
- `rwsim/dynamics.py`: equations of motion and total angular momentum
- `rwsim/sim.py`: fixed-step RK4 simulation loop, open and closed loop
- `rwsim/controller.py`: PID attitude controller with torque and wheel-speed limits, anti-windup, and SAFE/DAMP/HOLD/SLEW modes
- `rwsim/analysis.py`: step-response metrics (rise, overshoot, settling)
- `rwsim/sensors.py`: IMU noise, bias, yaw drift and delay; 14-bit encoder speed quantization
- `rwsim/scenarios.py`: slew, nudge, steady-disturbance and Monte Carlo scenarios
- `tests/`: verification tests (hand-calculated values, momentum conservation)
- `examples/`: runnable demos

## Results so far (simulation)
| Requirement | Result |
| --- | --- |
| RW-01 hold: back within ±2° after a 0.5 rad/s nudge in < 5 s | 0.85 s with noisy sensors |
| RW-02 slew: 90° in < 5 s, < 10% overshoot, wheel < 1200 rpm | 3.5 s, 4.9%, 140 rpm max |
| RW-04 robustness: RW-02 across 100 Monte Carlo runs (±20% inertia, random gyro bias) | 100/100 pass, worst 3.66 s and 6.4% |
| Physics check: momentum conserved to 0.01% over 60 s | Pass |

Known limitation: a steady 2 mN·m disturbance saturates the wheel after about 11 s and pointing is lost. Fixing that needs momentum dumping (planned for v4).
