// Blind position control on top of the stepper: 0 = fully closed (down),
// travel = fully open (up). No end switches, so limits are purely software.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int32_t pos;
    int32_t target;
    int32_t travel;
    bool moving;
    bool calibrated;
    bool uncertain;  // power was lost mid-move
    bool stalled;
    bool driver_ok;
    uint8_t cal_state;     // automatic limit search: 0 idle, 1 closing, 2 opening, 3 checking the full travel, 4 done, 5 failed
    const char *cal_msg;
    bool seeking;          // running towards the closed stop, waiting for a stall: DOWN now marks the stop
    int32_t drift;         // last tight close: counted position at which the stop was found (0 = no steps lost)
} motor_status_t;

void motor_init(void);
void motor_apply_settings(void);
void motor_set_microsteps(uint8_t ms);
int32_t motor_steps_per_rev(void);

void motor_up(void);
void motor_down(void);
void motor_stop(void);
void motor_goto_pct(float pct);
void motor_jog(int32_t steps);  // ignores soft limits, for calibration

esp_err_t motor_cal_closed(void);
esp_err_t motor_cal_open(void);
esp_err_t motor_cal_auto(void);  // find both ends by stall detection, in the background

void motor_boot_home(void);      // after a power-up: find the closed end again if the settings ask for it

void motor_get_status(motor_status_t *st);
float motor_pct(int32_t pos);
void motor_set_state_cb(void (*cb)(void));
bool motor_down_marks_stop(void);

// Position sensor (possensor.c)
bool motor_sweep(int32_t target, float rpm);   // one plain move at the given speed, without stall detection; waits for the end. True if the target was reached
int motor_sensor_mismatch(int32_t sensed);     // measured position differs from the count: 1 = a running move was stopped, 2 = the count was corrected, 0 = ignored  // true while the closed stop is being searched: DOWN must go to motor_down(), not motor_stop()
