// Buzzer and the two user LEDs.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum { LED_OFF, LED_ON, LED_BLINK_FAST, LED_BLINK_SLOW } led_mode_t;

void io_init(void);
void io_status_led(led_mode_t mode);   // LED_USER: Wi-Fi state
void io_motor_led(bool on);            // LED_USER_2: motor moving
void io_beep(uint8_t count, uint16_t ms);  // non-blocking, honours the beep setting
void io_beep_force(uint8_t count, uint16_t ms);
