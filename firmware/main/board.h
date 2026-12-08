// Pin map for the "Jalousie" motor controller PCB (SCH_Schematic1_2026-10-01.pdf)
// ESP32-S3-WROOM-1-N16R2 + TMC2209 + NEMA11 stepper.
#pragma once
#include "driver/gpio.h"
#include "driver/uart.h"

// TMC2209 (U1)
#define PIN_STEP        GPIO_NUM_4   // ESP_STEP -> STEP
#define PIN_SPREAD      GPIO_NUM_5   // SPREAD (low = StealthChop, register decides)
#define PIN_ENN         GPIO_NUM_6   // ENN (low = driver enabled)
#define PIN_TMC_CLK     GPIO_NUM_7   // CLK (held low = internal oscillator)
#define PIN_DIAG        GPIO_NUM_15  // DIAG (high = stall / driver error)
#define PIN_DIR         GPIO_NUM_16  // DIR
#define PIN_ADD0        GPIO_NUM_2   // MS1_AD0 (UART address bit 0)
#define PIN_ADD1        GPIO_NUM_1   // MS2_AD1 (UART address bit 1)
#define PIN_UART_RX     GPIO_NUM_12  // UART_RX  (0R to PDN_UART)
#define PIN_UART_TX     GPIO_NUM_13  // UART_TX  (1k to PDN_UART)

// User I/O
#define PIN_BTN_UP      GPIO_NUM_47  // CONTROL1, SW3, 10k pull-up, active low
#define PIN_BTN_DOWN    GPIO_NUM_21  // CONTROL2, SW4, 10k pull-up, active low
#define PIN_BUZZER      GPIO_NUM_48  // BUZZER1, 4 kHz
#define PIN_LED_STATUS  GPIO_NUM_10  // LED_USER   (LED2)
#define PIN_LED_MOTOR   GPIO_NUM_11  // LED_USER_2 (LED3)

// Populated but unused by this firmware
#define PIN_I2C_SDA     GPIO_NUM_8   // DS3231 RTC
#define PIN_I2C_SCL     GPIO_NUM_9
#define PIN_RTC_WAKE    GPIO_NUM_38  // DS3231 INT#/SQW via 74AUP1G14
#define PIN_IR_RX       GPIO_NUM_14  // IRM-H638 IR receiver

#define TMC_UART_NUM    UART_NUM_1
#define TMC_UART_BAUD   115200
#define TMC_SLAVE_ADDR  0            // ADD0 = ADD1 = low
#define TMC_RSENSE_OHM  0.150f       // R26 / R27

#define MOTOR_FULL_STEPS_PER_REV 200 // NEMA11, 1.8 deg

// Position sensor board ps v0.2 on the I2C terminal H5 (shares the bus with the DS3231 at 0x68)
#define PS_I2C_PORT       I2C_NUM_0
#define PS_I2C_HZ         100000
#define PS_I2C_TIMEOUT_MS 20
#define PS_MUX_ADDR       0x70       // TCA9548A, A0..A2 to ground
#define PS_HALL_ADDR      0x35       // TMAG5273A1, all four the same, one per switch channel
#define PS_RANGE_MT       80.0f      // full scale used (the A1 version offers 40 or 80 mT)
#define PS_PROBE_MS       3000       // how often a missing board or sensor is looked for again
#define PS_OVERRUN        2.5f       // the position is followed this many table entries past either end of the table
#define PS_BOOT_WAIT_MS   1500       // after power-up: wait this long for the first good reading before falling back to the stall search
#define PS_MIN_PEAK_MT    5.0f       // a recording run that never sees this much field has no magnet
