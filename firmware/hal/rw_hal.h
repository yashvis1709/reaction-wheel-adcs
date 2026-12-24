/*
 * rw_hal.h - hardware abstraction layer (HAL)
 *
 * The only file the application talks to for hardware. There are two
 * implementations of these functions:
 *   hal/sim/rw_hal_sim.c   - on the PC, fed by the Python simulator
 *   esp32/main/rw_hal_esp32.c - on the ESP32-S3 flight controller board
 * The application (app/rw_app.c) and the controller don't know which one
 * they are running on. That is what lets the exact same code be tested
 * software-in-the-loop now and flown on the board later.
 */
#ifndef RW_HAL_H
#define RW_HAL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Set up the buses and pins. Returns 0 on success. */
int rw_hal_init(void);

/* IMU (BNO085): platform yaw angle (rad) and yaw rate (rad/s).
 * Returns false if no fresh reading is available. */
bool rw_hal_read_imu(float *yaw_rad, float *rate_rad_s);

/* Encoder (AS5048A): wheel angle relative to the platform, in [0, 2*pi) rad.
 * Returns false if the read failed. */
bool rw_hal_read_wheel_angle(float *angle_rad);

/* Motor driver (DRV8313): enable or disable all three phases. */
void rw_hal_motor_enable(bool on);

/* Motor driver: commanded torque on the wheel (N*m). */
void rw_hal_motor_set_torque(float tau);

/* Battery voltage from the divider on VBAT_SENSE (V). */
float rw_hal_battery_volts(void);

#ifdef __cplusplus
}
#endif

#endif /* RW_HAL_H */
