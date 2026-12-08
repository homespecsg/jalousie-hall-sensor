// Position sensor board ps v0.2 (../../pos-sensor): four TMAG5273A1 hall sensors behind a TCA9548A I2C switch, read
// over the I2C terminal H5. A magnet in the fork plate travels over them. The firmware records the field of all four
// sensors once over the whole travel (a table against the step count) and afterwards finds the carriage position by
// looking the present reading up in that table.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define PS_SENSORS 4

typedef struct {
    uint8_t mode;               // setting: 0 off, 1 read and show, 2 also correct the step count and stop on lost steps
    bool bus;                   // the I2C switch on the sensor board answers
    bool present[PS_SENSORS];
    float mt[PS_SENSORS][3];    // last field reading, mT (x, y, z of each chip)
    bool table;                 // a recorded table is stored
    bool referenced;            // ... and its place against the step count is known
    bool valid;                 // the last reading fits the table
    float fit_mt;               // how well it fits (rms difference per value)
    int32_t pos;                // measured position in steps (only meaningful with valid)
    int32_t diff;               // measured minus counted position
    uint8_t rec;                // recording run: 0 idle, 1 going to 0 %, 2 recording, 3 check run back, 4 done, 5 failed
    const char *msg;
    uint32_t stops;             // moves stopped because steps were lost (since power-up)
    uint32_t fixes;             // step count corrected at standstill (since power-up)
    uint32_t errors;            // failed I2C readings (since power-up)
} ps_status_t;

#include "sdkconfig.h"

#if CONFIG_JAL_POSITION_SENSOR
void possensor_init(void);
void possensor_get(ps_status_t *st);
esp_err_t possensor_record(void);   // one slow run over the whole travel, in the background
esp_err_t possensor_clear(void);    // forget the table

// True and the measured position if the sensor is in charge (mode 2), has a referenced table and a fresh reading that
// fits it. Waits up to wait_ms for such a reading (0 = do not wait).
bool possensor_position(int32_t *pos, uint32_t wait_ms);

// The user has redefined the step count by hand ("Set closed here", limit search): keep the table in place on the
// mechanics by noting where the count now stands against it.
void possensor_align(void);

#else   // sensor support not built: the motor code runs on the step count alone
static inline void possensor_init(void) {}
static inline bool possensor_position(int32_t *pos, uint32_t wait_ms) { (void)pos; (void)wait_ms; return false; }
static inline void possensor_align(void) {}
#endif
