/*
 * main.c - reaction wheel flight controller firmware (ESP32-S3)
 *
 * Two tasks, one per core, as planned in v1:
 *   core 1: control task, rw_app_step() every 5 ms (200 Hz), highest priority
 *   core 0: telemetry task, status once a second (Wi-Fi later)
 * The control loop never waits on the telemetry side, so a Wi-Fi hiccup
 * can't upset it.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "rw_app.h"
#include "rw_hal.h"

static const char *TAG = "rw";
static rw_app_t s_app;
static volatile int64_t s_step_max_us; /* worst-case time of one control step */

static void control_task(void *arg)
{
    (void)arg;
    rw_config_t cfg = rw_default_config();
    rw_app_init(&s_app, &cfg);

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(5);
    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        int64_t t0 = esp_timer_get_time();
        rw_app_step(&s_app);
        int64_t took = esp_timer_get_time() - t0;
        if (took > s_step_max_us) {
            s_step_max_us = took;
        }
    }
}

static void telemetry_task(void *arg)
{
    (void)arg;
    static const char *modes[] = {"SAFE", "DAMP", "HOLD", "SLEW"};
    static const char *faults[] = {"none", "low battery", "IMU", "encoder"};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ESP_LOGI(TAG, "mode %s, fault %s, theta %.3f rad, wheel %.1f rad/s, "
                      "tau %.4f N*m, worst step %lld us of 5000",
                 modes[s_app.ctrl.mode], faults[s_app.fault], (double)s_app.theta,
                 (double)s_app.Omega, (double)s_app.tau, (long long)s_step_max_us);
    }
}

void app_main(void)
{
    if (rw_hal_init() != 0) {
        ESP_LOGE(TAG, "HAL init failed, staying off");
        return;
    }
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL,
                            configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(telemetry_task, "telemetry", 4096, NULL, 5, NULL, 0);
}
