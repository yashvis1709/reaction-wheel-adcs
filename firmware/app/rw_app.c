/*
 * rw_app.c - see rw_app.h
 */
#include "rw_app.h"
#include "rw_hal.h"

static void go_safe(rw_app_t *app, rw_fault_t why)
{
    if (app->fault == RW_FAULT_NONE) {
        app->fault = why;
    }
    rw_set_mode(&app->ctrl, RW_SAFE, app->theta);
    rw_hal_motor_set_torque(0.0f);
    rw_hal_motor_enable(false);
}

void rw_app_init(rw_app_t *app, const rw_config_t *cfg)
{
    rw_init(&app->ctrl, cfg);
    app->theta = app->w_p = app->Omega = 0.0f;
    app->tau = 0.0f;
    app->prev_wheel_angle = 0.0f;
    app->have_prev_angle = false;
    app->imu_missed = app->enc_missed = 0;
    app->fault = RW_FAULT_NONE;
    rw_hal_motor_set_torque(0.0f);
    rw_hal_motor_enable(false);
}

void rw_app_step(rw_app_t *app)
{
    float yaw, rate, wheel_angle;

    /* 1. Sensors. On a missed reading, keep the last value for a few cycles. */
    if (rw_hal_read_imu(&yaw, &rate)) {
        app->theta = yaw;
        app->w_p = rate;
        app->imu_missed = 0;
    } else {
        app->imu_missed++;
    }

    if (rw_hal_read_wheel_angle(&wheel_angle)) {
        if (app->have_prev_angle) {
            /* Wheel speed = change in angle / time. rw_wrap_angle handles
             * the jump from 2*pi back to 0 once per revolution. */
            float d = rw_wrap_angle(wheel_angle - app->prev_wheel_angle);
            app->Omega = d / app->ctrl.cfg.dt;
        }
        app->prev_wheel_angle = wheel_angle;
        app->have_prev_angle = true;
        app->enc_missed = 0;
    } else {
        app->enc_missed++;
    }

    /* 2. Safety checks */
    if (rw_hal_battery_volts() < RW_APP_VBAT_MIN) {
        go_safe(app, RW_FAULT_LOW_BATTERY);
    } else if (app->imu_missed >= RW_APP_MAX_MISSED) {
        go_safe(app, RW_FAULT_IMU);
    } else if (app->enc_missed >= RW_APP_MAX_MISSED) {
        go_safe(app, RW_FAULT_ENCODER);
    }

    /* 3. Control */
    app->tau = rw_update(&app->ctrl, app->theta, app->w_p, app->Omega);

    /* 4. Actuate */
    rw_hal_motor_enable(app->ctrl.mode != RW_SAFE);
    rw_hal_motor_set_torque(app->tau);
}

/* Commands are refused while a fault is latched, so a low battery can't be
 * overridden by accident. */
void rw_app_hold(rw_app_t *app)
{
    if (app->fault == RW_FAULT_NONE) {
        rw_hold(&app->ctrl, app->theta);
    }
}

void rw_app_slew_to(rw_app_t *app, float target_rad)
{
    if (app->fault == RW_FAULT_NONE) {
        rw_slew_to(&app->ctrl, target_rad, app->theta);
    }
}

void rw_app_damp(rw_app_t *app)
{
    if (app->fault == RW_FAULT_NONE) {
        rw_set_mode(&app->ctrl, RW_DAMP, app->theta);
    }
}

void rw_app_safe(rw_app_t *app)
{
    rw_set_mode(&app->ctrl, RW_SAFE, app->theta);
}

void rw_app_clear_fault(rw_app_t *app)
{
    app->fault = RW_FAULT_NONE;
    app->imu_missed = app->enc_missed = 0;
}

int rw_app_sizeof(void)
{
    return (int)sizeof(rw_app_t);
}
