/*
 * rw_hal_esp32.c - HAL for the ESP32-S3 flight controller board.
 *
 * Done: motor enable/sleep pins (held off at boot), battery voltage via ADC.
 * Still to write once the parts are on a bench: the BNO085 IMU driver, the
 * AS5048A encoder over SPI, and field-oriented control for the motor. Until
 * then the IMU and encoder report "no reading", so the app correctly stays
 * in SAFE mode with the motor off.
 */
#include "rw_hal.h"
#include "rw_pins.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "rw_hal";
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_adc_cali;
static float s_tau;

int rw_hal_init(void)
{
    /* Motor driver pins first, driven low: the motor must never twitch at boot */
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_MOT_EN) | (1ULL << PIN_MOT_NSLEEP),
        .mode = GPIO_MODE_OUTPUT,
    };
    if (gpio_config(&out) != ESP_OK) {
        return -1;
    }
    gpio_set_level(PIN_MOT_EN, 0);
    gpio_set_level(PIN_MOT_NSLEEP, 0);

    gpio_config_t fault_in = {
        .pin_bit_mask = 1ULL << PIN_MOT_NFAULT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&fault_in);

    /* Battery sense ADC: 12 dB attenuation reads up to about 3.1 V */
    adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    if (adc_oneshot_new_unit(&unit, &s_adc) != ESP_OK) {
        return -2;
    }
    adc_oneshot_chan_cfg_t chan = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_oneshot_config_channel(s_adc, ADC_CHANNEL_0, &chan);
    adc_cali_curve_fitting_config_t cali = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_0,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali, &s_adc_cali) != ESP_OK) {
        ESP_LOGW(TAG, "ADC calibration unavailable, battery reading will be rough");
        s_adc_cali = NULL;
    }

    ESP_LOGI(TAG, "HAL ready (IMU, encoder and motor drivers not written yet)");
    return 0;
}

bool rw_hal_read_imu(float *yaw_rad, float *rate_rad_s)
{
    /* TODO: BNO085 game rotation vector + gyro over I2C (PIN_IMU_*) */
    *yaw_rad = 0.0f;
    *rate_rad_s = 0.0f;
    return false;
}

bool rw_hal_read_wheel_angle(float *angle_rad)
{
    /* TODO: AS5048A 14-bit angle over SPI2 (PIN_ENC_*) */
    *angle_rad = 0.0f;
    return false;
}

void rw_hal_motor_enable(bool on)
{
    gpio_set_level(PIN_MOT_NSLEEP, on ? 1 : 0);
    gpio_set_level(PIN_MOT_EN, on ? 1 : 0);
}

void rw_hal_motor_set_torque(float tau)
{
    /* TODO: field-oriented control: torque -> phase voltages -> MCPWM on
     * PIN_MOT_IN1..3, using the encoder angle for commutation */
    s_tau = tau;
    (void)s_tau;
}

float rw_hal_battery_volts(void)
{
    int raw = 0, mv = 0;
    if (adc_oneshot_read(s_adc, ADC_CHANNEL_0, &raw) != ESP_OK) {
        return 0.0f;
    }
    if (s_adc_cali != NULL) {
        adc_cali_raw_to_voltage(s_adc_cali, raw, &mv);
    } else {
        mv = raw * 3100 / 4095;
    }
    return (float)mv / 1000.0f * VBAT_DIVIDER_RATIO;
}
