/*
 * rw_hal_sim.c - HAL for software-in-the-loop on the PC.
 *
 * Instead of talking to chips, these functions read values that the Python
 * simulator writes in with the rw_sim_* setters, and record the motor
 * command for the simulator to read back.
 */
#include "rw_hal.h"
#include "rw_controller.h" /* for RW_API */

static float s_yaw, s_rate, s_wheel_angle, s_vbat = 12.0f, s_tau;
static bool s_imu_ok = true, s_enc_ok = true, s_motor_on;

/* ---- what the simulator calls ---- */
RW_API void rw_sim_set_imu(float yaw, float rate, bool ok)
{
    s_yaw = yaw;
    s_rate = rate;
    s_imu_ok = ok;
}

RW_API void rw_sim_set_wheel_angle(float angle, bool ok)
{
    s_wheel_angle = angle;
    s_enc_ok = ok;
}

RW_API void rw_sim_set_battery(float volts) { s_vbat = volts; }
RW_API float rw_sim_get_torque(void) { return s_motor_on ? s_tau : 0.0f; }
RW_API bool rw_sim_get_motor_on(void) { return s_motor_on; }

/* ---- the HAL the application calls ---- */
int rw_hal_init(void) { return 0; }

bool rw_hal_read_imu(float *yaw_rad, float *rate_rad_s)
{
    *yaw_rad = s_yaw;
    *rate_rad_s = s_rate;
    return s_imu_ok;
}

bool rw_hal_read_wheel_angle(float *angle_rad)
{
    *angle_rad = s_wheel_angle;
    return s_enc_ok;
}

void rw_hal_motor_enable(bool on) { s_motor_on = on; }
void rw_hal_motor_set_torque(float tau) { s_tau = tau; }
float rw_hal_battery_volts(void) { return s_vbat; }
