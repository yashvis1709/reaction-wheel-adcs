/*
 * rw_pins.h - ESP32-S3 pin map, from docs/pcb/design.md.
 * Change a pin here and on the schematic together.
 */
#ifndef RW_PINS_H
#define RW_PINS_H

/* AS5048A encoder, SPI2 default pins */
#define PIN_ENC_CS 10
#define PIN_ENC_MOSI 11
#define PIN_ENC_SCK 12
#define PIN_ENC_MISO 13

/* BNO085 IMU, I2C */
#define PIN_IMU_SDA 8
#define PIN_IMU_SCL 9
#define PIN_IMU_INT 7
#define PIN_IMU_RST 6

/* DRV8313 motor driver */
#define PIN_MOT_IN1 4
#define PIN_MOT_IN2 5
#define PIN_MOT_IN3 15
#define PIN_MOT_EN 16      /* EN1-3 tied together. Low = all phases off */
#define PIN_MOT_NSLEEP 17  /* Low = driver asleep */
#define PIN_MOT_NFAULT 18  /* Open drain, low = fault */

/* Battery sense: GPIO1 = ADC1 channel 0. Divider 100k / 22k */
#define VBAT_DIVIDER_RATIO ((100.0f + 22.0f) / 22.0f)

#define PIN_STATUS_LED 48

#endif /* RW_PINS_H */
