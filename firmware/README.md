# Firmware

`controller/rw_controller.c` is the attitude controller as it will run on the
ESP32-S3: plain C99, single-precision floats, no heap, no OS calls. It is a
line-for-line port of `rwsim/controller.py`.

## Software-in-the-loop (SIL)
Before there is any hardware, the C controller is tested by compiling it on the
PC and letting it fly the Python simulator:

- `rwsim/c_controller.py` compiles it into `build/` and loads it with `ctypes`.
  `CController` has the same interface as the Python `Controller`, so every
  scenario runs unchanged.
- `tests/test_c_controller.py` checks that the C and Python controllers give
  the same torque for thousands of random inputs and commands, and that the C
  controller meets RW-01 and RW-02 in closed loop, including with noisy sensors.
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

## Coming next
- Hardware abstraction layer: IMU (BNO085), encoder (AS5048A), motor driver
- ESP-IDF project for the ESP32-S3 with a 200 Hz control task
