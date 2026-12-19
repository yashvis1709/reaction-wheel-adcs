# Requirements and verification

v1 is simulation only. Every requirement below is checked by an automated test
(`pytest`) or a demo script, so the evidence can be regenerated at any time.

| ID | Requirement | Method | Evidence | Status |
| --- | --- | --- | --- | --- |
| RW-00 | With friction and control off, total angular momentum stays constant to within 0.01% over 60 s | Test | `tests/test_dynamics.py::test_momentum_conserved_without_friction` | Pass |
| RW-01 | After a 0.5 rad/s nudge, the platform returns within ±2° of its heading in under 5 s | Test | `tests/test_controller.py::test_requirement_hold_after_nudge`, `tests/test_realism.py::test_requirement_nudge_with_noisy_sensors` (0.85 s) | Pass |
| RW-02 | A commanded 90° slew settles within ±2° in under 5 s, with under 10% overshoot, and the wheel stays under 1200 rpm | Test | `tests/test_controller.py::test_requirement_slew_90_deg`, `tests/test_realism.py::test_requirement_slew_with_noisy_sensors` (3.5 s, 4.9%, 140 rpm) | Pass |
| RW-03 | RW-01 and RW-02 hold with realistic sensors: IMU noise, yaw drift, gyro noise, 10 ms delay, 14-bit encoder | Test | `tests/test_realism.py` | Pass |
| RW-04 | RW-02 holds across 100 Monte Carlo runs with ±20% inertia error and gyro bias up to ±0.01 rad/s | Analysis | `examples/monte_carlo_demo.py`: 100/100 pass, worst 3.66 s and 6.4% ([plot](monte_carlo.png)) | Pass |
| RW-05 | Motor torque never exceeds 0.06 N·m and the controller never drives the wheel past its speed limit | Test | `tests/test_controller.py::test_torque_is_clamped`, `::test_wheel_speed_limit_blocks_torque` | Pass |

## Known limitations

| Limitation | Effect | Plan |
| --- | --- | --- |
| No momentum dumping | A steady 2 mN·m disturbance saturates the wheel after about 11 s and pointing is lost ([plot](saturation.png)) | Magnetorquer dumping in v4 |
| Parameters are estimates | Inertias, friction and sensor noise come from datasheets and hand calculations | Measure on hardware and rerun |
| Motor modelled as an ideal torque source | Ignores current loop, back-EMF and torque ripple | Add motor electrical model in v2 |
