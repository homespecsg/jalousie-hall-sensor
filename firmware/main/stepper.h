// Step/dir pulse generator with trapezoidal acceleration, driven by a GPTimer ISR.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STEPPER_MAX_SPS   40000.0f  // step-rate ceiling for the ISR
#define STEPPER_MAX_ACCEL 65000.0f  // steps/s^2, keeps ISR maths in 32 bits

void stepper_init(TaskHandle_t notify_on_stop);
void stepper_set_profile(float max_sps, float accel_sps2);

void stepper_move_to(int32_t target);  // retargets on the fly, reverses smoothly
void stepper_stop(void);               // decelerate to a stop
void stepper_halt(void);               // stop on the next step, ISR-safe

bool stepper_running(void);
int32_t stepper_position(void);
int32_t stepper_target(void);
uint32_t stepper_steps_since_start(void);
void stepper_set_position(int32_t pos);  // ignored while running
