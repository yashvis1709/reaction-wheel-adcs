/*
 * rw_app.h - the flight application: one control cycle at 200 Hz
 *
 * Each cycle: read the sensors through the HAL, turn the encoder angle into
 * a wheel speed, run the controller, and send the torque to the motor. It
 * also owns the safety checks that force SAFE mode (motor off):
 *   - battery below RW_APP_VBAT_MIN
 *   - the IMU or encoder failing for RW_APP_MAX_MISSED cycles in a row
 */
#ifndef RW_APP_H
#define RW_APP_H

#include <stdbool.h>
#include "rw_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RW_APP_VBAT_MIN 9.0f  /* V, 3.0 V per cell on a 3S LiPo */
#define RW_APP_MAX_MISSED 5   /* cycles, 25 ms at 200 Hz */

typedef enum {
    RW_FAULT_NONE = 0,
    RW_FAULT_LOW_BATTERY = 1,
    RW_FAULT_IMU = 2,
    RW_FAULT_ENCODER = 3
} rw_fault_t;

typedef struct {
    rw_controller_t ctrl;
    float theta, w_p, Omega; /* last measurements used */
    float tau;               /* last torque command */
    float prev_wheel_angle;
    bool have_prev_angle;
    int imu_missed, enc_missed;
    rw_fault_t fault;        /* latched until rw_app_clear_fault() */
} rw_app_t;

RW_API void rw_app_init(rw_app_t *app, const rw_config_t *cfg);

/* One control cycle. Call every cfg->dt seconds. */
RW_API void rw_app_step(rw_app_t *app);

/* Commands (from the ground station / laptop) */
RW_API void rw_app_hold(rw_app_t *app);
RW_API void rw_app_slew_to(rw_app_t *app, float target_rad);
RW_API void rw_app_damp(rw_app_t *app);
RW_API void rw_app_safe(rw_app_t *app);
RW_API void rw_app_clear_fault(rw_app_t *app);

/* Size of rw_app_t, so the PC-side wrapper can check it matches. */
RW_API int rw_app_sizeof(void);

#ifdef __cplusplus
}
#endif

#endif /* RW_APP_H */
