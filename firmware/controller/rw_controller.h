/*
 * rw_controller.h - single-axis reaction wheel attitude controller (C port)
 *
 * This is the same control law as rwsim/controller.py, written the way it
 * will run on the ESP32-S3: plain C99, single-precision floats (the S3 has a
 * hardware FPU for float, not double), no heap, no OS calls. The same file is
 * compiled on a PC and driven by the Python simulator (software-in-the-loop).
 *
 * Sign convention: the controller decides the torque it wants ON THE PLATFORM,
 * u. The motor pushes the wheel with tau and the platform with -tau, so
 * tau = -u. rw_update() returns tau, the motor torque command.
 */
#ifndef RW_CONTROLLER_H
#define RW_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define RW_API __declspec(dllexport)
#else
#define RW_API
#endif

typedef enum {
    RW_SAFE = 0, /* motor off (default at start) */
    RW_DAMP = 1, /* stop the platform spinning, ignore the angle */
    RW_HOLD = 2, /* hold the current target angle */
    RW_SLEW = 3  /* move to a new target, reference ramped at a max rate */
} rw_mode_t;

typedef struct {
    float Kp;      /* N*m/rad */
    float Ki;      /* N*m/(rad*s) */
    float Kd;      /* N*m*s/rad */
    float Kd_damp; /* N*m*s/rad, rate gain used in DAMP */
} rw_gains_t;

typedef struct {
    rw_gains_t gains;
    float dt;              /* control period (s) */
    float slew_rate_max;   /* rad/s, how fast the reference moves in SLEW */
    float tau_max;         /* N*m, motor torque limit */
    float wheel_max_rad_s; /* rad/s, wheel speed limit */
} rw_config_t;

typedef struct {
    rw_config_t cfg;
    rw_mode_t mode;
    float target;   /* final angle we want (rad) */
    float ref;      /* current reference the PID tracks (rad) */
    float integral; /* integral of the angle error (rad*s) */
    bool saturated; /* true when the torque or wheel speed limit was hit */
} rw_controller_t;

/* Defaults that match rwsim/params.py and rwsim/controller.py */
RW_API rw_config_t rw_default_config(void);

RW_API void rw_init(rw_controller_t *c, const rw_config_t *cfg);

/* Commands (what the laptop or a scenario would send) */
RW_API void rw_set_mode(rw_controller_t *c, rw_mode_t mode, float theta_now);
RW_API void rw_hold(rw_controller_t *c, float theta_now);
RW_API void rw_slew_to(rw_controller_t *c, float target, float theta_now);

/* The control law, called once per control period.
 * Measurements in: platform angle (rad), platform rate (rad/s), wheel speed (rad/s).
 * Returns the motor torque command tau (N*m). */
RW_API float rw_update(rw_controller_t *c, float theta, float w_p, float Omega);

/* Wrap an angle to [-pi, pi) so the platform takes the short way round. */
RW_API float rw_wrap_angle(float a);

/* Size of rw_controller_t, so the PC-side wrapper can check it matches. */
RW_API int rw_sizeof_controller(void);

#ifdef __cplusplus
}
#endif

#endif /* RW_CONTROLLER_H */
