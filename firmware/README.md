# Firmware

The flight software for the ESP32-S3, in layers. Everything except the
bottom layer is plain C99 that also compiles on a PC, so it is tested against
the Python simulator before any hardware exists.

| Layer | Files | Job |
| --- | --- | --- |
| Controller | `controller/rw_controller.c` | The control law: PID, limits, anti-windup, SAFE/DAMP/HOLD/SLEW. Line-for-line port of `rwsim/controller.py`, single-precision floats, no heap |
| Application | `app/rw_app.c` | One 200 Hz cycle: read sensors, wheel speed from encoder angle, safety checks, controller, motor command |
| Hardware abstraction (HAL) | `hal/rw_hal.h` | The only hardware interface the app sees |
| HAL, PC version | `hal/sim/rw_hal_sim.c` | Fed by the Python simulator |
| HAL, board version | `esp32/main/rw_hal_esp32.c` | Talks to the real chips |
| ESP-IDF project | `esp32/` | FreeRTOS tasks: 200 Hz control on core 1, telemetry on core 0 |

Safety checks in the app force SAFE mode (motor off) and latch a fault when
the battery drops below 9.0 V (3.0 V per cell), or the IMU or encoder misses
5 cycles in a row (25 ms). Commands are refused until the fault is cleared.

## Software-in-the-loop (SIL)
Before there is any hardware, the C controller is tested by compiling it on the
PC and letting it fly the Python simulator:

- `rwsim/c_controller.py` compiles it into `build/` and loads it with `ctypes`.
  `CController` (control law only) and `CApp` (the whole application through
  the PC HAL) have the same interface as the Python `Controller`, so every
  scenario runs unchanged.
- `tests/test_c_controller.py` checks that the C and Python controllers give
  the same torque for thousands of random inputs and commands, and that the C
  controller meets RW-01 and RW-02 in closed loop, including with noisy sensors.
- `tests/test_c_app.py` flies the whole C application: wheel speed from the
  14-bit encoder angle, the 90° slew requirement, and the safety checks
  (low battery, lost IMU or encoder, an IMU dropout halfway through a slew).
- `examples/sil_demo.py` plots both controllers on the same slew. The largest
  angle difference is about 5e-5 degrees (float vs double rounding).

![SIL comparison](../docs/sil_compare.png)

## Getting a C compiler on Windows
1. Install MSYS2 from https://www.msys2.org/ (default folder `C:\msys64`).
2. In the "MSYS2 UCRT64" terminal it opens, run:
   `pacman -S mingw-w64-ucrt-x86_64-gcc`
3. Add `C:\msys64\ucrt64\bin` to your Windows PATH (Start menu, "Edit the system
   environment variables", Environment Variables, Path, New).
4. Open a new VS Code terminal and check: `gcc --version`

Then `pytest` runs the SIL tests too. Without a compiler they are skipped.

## Building for the ESP32-S3
GitHub builds `esp32/` with ESP-IDF v6.0 on every push (the firmware badge in
the main README). To build it yourself, install the ESP-IDF extension in
VS Code, open `firmware/esp32`, and run ESP-IDF: Build Your Project.

On a bare ESP32-S3 dev board it boots, holds the motor pins off, and prints
its status once a second. With no IMU or encoder connected it reports a fault
and stays in SAFE mode, which is the correct behaviour.

## Coming next
- BNO085 IMU driver (I2C)
- AS5048A encoder driver (SPI)
- Field-oriented control for the DRV8313
- Wi-Fi telemetry and commands
