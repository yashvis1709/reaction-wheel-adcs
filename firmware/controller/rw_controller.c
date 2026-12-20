/*
 * rw_controller.c - see rw_controller.h. Line-for-line port of
 * rwsim/controller.py, so the two can be compared directly in the tests.
 */
#include "rw_controller.h"

#include <math.h>

#define RW_PI 3.14159265358979323846f
#define RW_TWO_PI (2.0f * RW_PI)

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

float rw_wrap_angle(float a)
{
    /* Same as Python's (a + pi) % (2*pi) - pi. C's fmodf keeps the sign of
     * its first argument, so fold negative results back into [0, 2*pi). */
    float r = fmodf(a + RW_PI, RW_TWO_PI);
    if (r < 0.0f) {
        r += RW_TWO_PI;
    }
    return r - RW_PI;
}

rw_config_t rw_default_config(void)
{
    rw_config_t cfg;
    cfg.gains.Kp = 0.0135f;
    cfg.gains.Ki = 0.005f;
    cfg.gains.Kd = 0.0063f;
    cfg.gains.Kd_damp = 0.006f;
    cfg.dt = 1.0f / 200.0f;
    cfg.slew_rate_max = 1.0f;
    cfg.tau_max = 0.06f;
    cfg.wheel_max_rad_s = 1200.0f * RW_TWO_PI / 60.0f;
    return cfg;
}

void rw_init(rw_controller_t *c, const rw_config_t *cfg)
{
    c->cfg = *cfg;
    c->mode = RW_SAFE;
    c->target = 0.0f;
    c->ref = 0.0f;
    c->integral = 0.0f;
    c->saturated = false;
}

void rw_set_mode(rw_controller_t *c, rw_mode_t mode, float theta_now)
{
    c->mode = mode;
    c->integral = 0.0f;
    if (mode == RW_HOLD || mode == RW_DAMP || mode == RW_SAFE) {
        c->target = theta_now;
        c->ref = theta_now;
    }
}

void rw_hold(rw_controller_t *c, float theta_now)
{
    rw_set_mode(c, RW_HOLD, theta_now);
}

void rw_slew_to(rw_controller_t *c, float target, float theta_now)
{
    c->mode = RW_SLEW;
    c->integral = 0.0f;
    c->ref = theta_now;
    c->target = target;
}

float rw_update(rw_controller_t *c, float theta, float w_p, float Omega)
{
    const rw_gains_t *g = &c->cfg.gains;
    float u;
    float tau;

    c->saturated = false;

    if (c->mode == RW_SAFE) {
        return 0.0f;
    }

    if (c->mode == RW_DAMP) {
        u = -g->Kd_damp * w_p;
    } else {
        float e;
        if (c->mode == RW_SLEW) {
            /* Move the reference toward the target at a limited rate. When the
             * target is within one step, land on it exactly (in float the sum
             * ref + step may not equal target bit for bit). */
            float step = rw_wrap_angle(c->target - c->ref);
            float max_step = c->cfg.slew_rate_max * c->cfg.dt;
            if (fabsf(step) <= max_step) {
                c->ref = c->target;
                c->mode = RW_HOLD; /* arrived: switch to holding */
            } else {
                c->ref += clampf(step, -max_step, max_step);
            }
        }
        e = rw_wrap_angle(c->ref - theta);
        /* PID with the derivative taken on the measured rate */
        u = g->Kp * e + g->Ki * c->integral - g->Kd * w_p;
    }

    tau = -u; /* torque on the wheel */

    /* Limit 1: motor torque */
    if (fabsf(tau) > c->cfg.tau_max) {
        tau = copysignf(c->cfg.tau_max, tau);
        c->saturated = true;
    }
    /* Limit 2: wheel speed. Don't push the wheel further past its limit. */
    if (fabsf(Omega) >= c->cfg.wheel_max_rad_s && tau * Omega > 0.0f) {
        tau = 0.0f;
        c->saturated = true;
    }

    /* Anti-windup: only integrate while HOLDING and not saturated. */
    if (c->mode == RW_HOLD && !c->saturated) {
        c->integral += rw_wrap_angle(c->ref - theta) * c->cfg.dt;
    }

    return tau;
}

int rw_sizeof_controller(void)
{
    return (int)sizeof(rw_controller_t);
}
