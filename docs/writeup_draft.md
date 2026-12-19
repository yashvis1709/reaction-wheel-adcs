# Draft write-up (edit this into your own words before posting)

**Building a reaction wheel attitude control simulator from scratch**

Satellites can't push against anything to turn, so most of them point using reaction wheels: spin a flywheel one way and the spacecraft turns the other way. I wanted to understand how that works end to end, so I built a single-axis version in Python: a platform hanging from a swivel, a flywheel driven by a brushless motor, and a controller that points the platform where I tell it to.

**Physics first, and proving it.** I derived the equations of motion for the platform and the wheel from a free-body diagram, then wrote a fixed-step RK4 integrator. Before writing any controller I tested the physics: with friction and control switched off, total angular momentum has to stay constant no matter what the motor does. My simulation holds it to well under 0.01% over 60 seconds. That single test catches most sign errors and integration bugs.

**Control.** The controller is a PID running at 200 Hz against physics at 1 kHz, with the derivative taken on the measured rate, torque and wheel-speed limits, anti-windup, and a small state machine (SAFE, DAMP, HOLD, SLEW) like a real attitude control system. The controller file contains no physics. It only sees measurements, the same as firmware would, so it can be ported to a microcontroller later. A 90° slew settles in about 3.5 s with about 5% overshoot.

**Making it realistic.** I added sensor models (IMU noise, yaw drift, gyro bias, 10 ms delay, 14-bit encoder resolution) and friction, then ran a Monte Carlo study: 100 slews with the true inertia off by up to ±20% and random gyro bias. All 100 met the requirements.

**What went wrong (and what I learned).** Adding an integral term to remove a small steady pointing error made things much worse at first, with overshoot up to 27%. During a slew the platform naturally lags the moving reference, and the integrator was accumulating that lag. Integrating only while holding fixed it and cut the steady error from 0.35° to 0.08°. I also showed the system's main limitation: a constant disturbance slowly fills the wheel with momentum until it saturates, and pointing is lost. Real spacecraft dump that momentum with magnetorquers or thrusters, which is on my roadmap.

**Next.** Design a custom PCB for the controller (ESP32-S3, motor driver, IMU), run my controller in C against this simulator, do FEA on the flywheel, try LQR and a Kalman filter, and eventually extend to three axes in a 1U CubeSat form factor.

Code, tests and an interactive demo: github.com/yashvis1709/reaction-wheel-adcs

---
Résumé line: Built and verified a Python simulation of a reaction wheel attitude control system (RK4 dynamics, PID with anti-windup, sensor models); met ±2° pointing and 90° slew requirements across 100 Monte Carlo cases.
