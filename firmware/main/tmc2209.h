// TMC2209 single-wire UART configuration.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint16_t run_ma;
    uint8_t  hold_pct;
    uint16_t microsteps;
    bool     stealthchop;
    bool     invert_dir;
    bool     stall_detect;
    uint8_t  stall_thrs;
} tmc_config_t;

void tmc_init(void);
esp_err_t tmc_apply(const tmc_config_t *cfg);  // ESP_OK only if the driver acknowledged every write
void tmc_enable(bool on);
int tmc_sg_result(void);  // StallGuard load value 0..510 (low = high load), -1 if the read failed
