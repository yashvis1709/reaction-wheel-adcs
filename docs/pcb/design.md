# Flight controller PCB, rev A (design spec)

One board that does everything the reaction wheel needs: read the IMU and the
wheel encoder, run the controller from `firmware/controller/` at 200 Hz, and
drive the brushless motor. Rev A is designed in Altium Designer and taken
through design-rule checks and a fab-ready export, but not ordered yet.
The Altium project lives in `hardware/rw-flight-controller/`.

## Requirements
| ID | Requirement | Why |
| --- | --- | --- |
| PCB-01 | Runs from a 3S LiPo (9.0 to 12.6 V) | GM3506 gimbal motor is rated for 12 V class supplies |
| PCB-02 | Drives a 3-phase BLDC at ≥ 1 A per phase | GM3506 is about 5.6 Ω per phase, so 12 V / 5.6 Ω ≈ 2 A stall |
| PCB-03 | Programs and powers its logic over USB-C, with the motor off | Safe bench work: no battery means the motor can't spin |
| PCB-04 | Survives the battery plugged in backwards | It will happen eventually |
| PCB-05 | Measures battery voltage | Low-battery cutoff, logged with telemetry |
| PCB-06 | SPI to the AS5048A encoder, I2C to the BNO085 IMU, on locking connectors | Cables to the motor and IMU must not fall out while spinning |
| PCB-07 | Fits a 50 × 50 mm, 2-layer board | Cheap to fab later, fits on the platform |

## Block diagram
```
 3S LiPo ──XT30──► fuse ──► reverse-polarity P-FET ──┬──► VMOT (9–12.6 V) ──► DRV8313 ──► motor (3 phases)
                                                     │                          ▲
                                                     ├──► divider ──► ADC       │ PWM / enable / fault
                                                     │                          │
                                                     └──► Schottky ─┐           │
 USB-C 5 V ──► ESD ──► Schottky ────────────────────────────────────┴──► 3.3 V buck ──► ESP32-S3 module
                                                                                         │      │
                                                                       AS5048A ◄── SPI ──┘      └── I2C ──► BNO085
                                                                     (on the motor)                    (on the platform)
```

## Parts
| Block | Part | Why this one |
| --- | --- | --- |
| MCU | ESP32-S3-WROOM-1-N16R8 module | Dual core with a single-precision FPU (the C controller uses float). Built-in USB, so no USB-serial chip. The module has the antenna, crystal and flash already certified. |
| Motor driver | TI DRV8313 (HTSSOP-28) | 3 half-bridges, 8–60 V, 2.5 A peak, built-in fault reporting. Same chip as the SimpleFOC Mini, so SimpleFOC firmware works on it. |
| 3.3 V supply | Diodes Inc AP63203 (fixed 3.3 V buck, 3.8–32 V in, 2 A) | Only needs an inductor and a few capacitors. A linear regulator from 12.6 V would burn (12.6 − 3.3) × 0.3 A ≈ 2.8 W. |
| Reverse polarity | P-channel MOSFET (30 V, e.g. AO3401A) with a 10 V Zener + resistor on the gate | Much lower loss than a series diode. The Zener keeps the gate inside its ±12 V limit at 12.6 V. |
| Power ORing | 2 × Schottky diodes (e.g. SS34) | USB and battery can both feed the buck without fighting each other |
| Fuse | 3 A polyfuse or blade fuse | Protects the battery wiring if the driver shorts |
| USB | USB-C receptacle (USB 2.0), 2 × 5.1 kΩ on CC1/CC2, USBLC6-2SC6 ESD | The CC resistors tell a USB-C charger to supply 5 V |
| Connectors | XT30 (battery), JST-GH 6-pin (encoder), JST-SH 4-pin Qwiic/STEMMA QT (IMU), 3-pin screw terminal or JST-XH (motor) | Locking, and the IMU connector matches the Adafruit BNO085 breakout |
| User I/O | BOOT and RESET buttons, status LED, power LED | BOOT (GPIO0) is needed to force the bootloader if firmware crashes |

## ESP32-S3 pin map
Pins to avoid on this module: GPIO0/3/45/46 are strapping pins (they set the boot
mode), GPIO19/20 are USB, GPIO26–37 are used by the flash and octal PSRAM.

| Signal | GPIO | Notes |
| --- | --- | --- |
| USB D− / D+ | 19 / 20 | Native USB, programming and serial console |
| ENC_CS / MOSI / SCK / MISO | 10 / 11 / 12 / 13 | SPI2 default pins (fastest, no GPIO matrix) |
| IMU_SDA / IMU_SCL | 8 / 9 | 4.7 kΩ pull-ups to 3.3 V |
| IMU_INT / IMU_RST | 7 / 6 | BNO085 data-ready interrupt and reset |
| MOT_IN1 / IN2 / IN3 | 4 / 5 / 15 | PWM via the MCPWM peripheral, 20–25 kHz |
| MOT_EN (EN1–3 tied) | 16 | Low = all phases off (SAFE mode in hardware) |
| MOT_nSLEEP / nFAULT | 17 / 18 | nFAULT is open-drain: needs a pull-up |
| VBAT_SENSE | 1 | ADC1 channel 0. Divider 100 kΩ / 22 kΩ: 12.6 V → 2.27 V |
| STATUS_LED | 48 | |
| BOOT button | 0 | Pull-up, button to ground |

## Power budget (3.3 V rail)
| Load | Typical | Peak |
| --- | --- | --- |
| ESP32-S3 (Wi-Fi on) | 100 mA | 500 mA |
| BNO085 | 15 mA | 20 mA |
| AS5048A | 15 mA | 15 mA |
| LEDs, pull-ups | 5 mA | 10 mA |
| **Total** | **~135 mA** | **~545 mA** |

The AP63203 gives 2 A, so there's plenty of margin. From USB this is about
0.6 W peak, inside the 2.5 W a USB 2.0 port supplies.

## Layout rules
- Keep the motor current loop (VMOT bulk capacitor → DRV8313 → ground) short and on wide traces (≥ 1 mm for 2 A on 1 oz copper).
- Solid ground plane on the bottom layer, not split.
- The DRV8313 has a thermal pad on its underside: solder it to a ground copper area with a grid of vias.
- Keep the antenna end of the ESP32 module over the board edge, with no copper under it.
- Put the 100 nF decoupling capacitors right next to each IC's power pins.
- Put the buck's switching node (the pin that drives the inductor) far from the IMU and encoder lines.

## Done when
- [ ] Project compiles with zero ERC (electrical rules check) errors
- [ ] Every part has a footprint, checked against its datasheet
- [ ] Layout passes DRC (design rules check) with JLCPCB's 2-layer rules
- [ ] Gerbers, drill files, BOM and pick-and-place exported (Output Job file)
- [ ] Schematic exported as PDF for people without Altium
- [ ] 3D render for the README
