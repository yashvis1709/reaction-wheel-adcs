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
```

## Layout
- `rwsim/params.py`: every physical parameter, with its source
- `rwsim/dynamics.py`: equations of motion and total angular momentum
- `rwsim/sim.py`: fixed-step RK4 simulation loop, open and closed loop
- `rwsim/controller.py`: PID attitude controller with torque and wheel-speed limits, anti-windup, and SAFE/DAMP/HOLD/SLEW modes
- `rwsim/analysis.py`: step-response metrics (rise, overshoot, settling)
- `tests/`: verification tests (hand-calculated values, momentum conservation)
- `examples/`: runnable demos
