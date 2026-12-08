#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define CFG_VERSION 1

typedef struct {
    uint32_t version;
    uint16_t run_ma;        // RMS motor current while moving
    uint8_t  hold_pct;      // standstill current, % of run current
    uint8_t  microsteps;    // 1..64
    float    speed_rpm;
    float    accel_rpm_s;
    int32_t  travel;        // microsteps from closed (0) to open
    bool     calibrated;
    bool     invert_dir;
    bool     stealthchop;
    bool     stall_detect;
    uint8_t  stall_thrs;    // TMC2209 SGTHRS
    bool     beep;
    bool     invert_btn;    // swap the UP/DOWN buttons
    uint32_t button_hold_ms;    // a button held this long stops the motor
    uint32_t button_reset_ms;   // both buttons held this long = Matter factory reset
    uint16_t button_debounce_ms;
    uint16_t beep_hz;
    uint16_t beep_ms;           // length of the normal confirmation beeps
    uint16_t beep_gap_ms;
    uint16_t fault_beep_ms;     // beeps on a stall or driver fault
    uint16_t commission_window_s; // pairing window after the last Matter fabric is removed
    uint16_t report_ms;         // how often the position is reported while moving
    uint16_t stop_wait_ms;      // how long a calibration waits for the motor to stop
    uint8_t  fault_beeps;
    uint8_t  stall_ignore_pct;  // StallGuard is ignored for this % of a revolution after start
    // Automatic limit search (runs into both ends until the driver reports a stall)
    uint16_t home_ma;           // motor current during the search
    uint8_t  home_thrs;         // TMC2209 SGTHRS during the search
    float    home_rpm;          // search speed
    float    home_backoff_rev;  // the open limit is set this far inside the stall position (closed: 0 % is the stop itself)
    float    home_max_rev;      // give up if no stall is found within this distance
    float    home_trim_rev;     // check run: a limit that still stalls is pulled in by this much, then the check repeats
    uint8_t  home_verify_tries; // how many check runs at most; 0 = no check run
    float    home_retry_rev;    // no stall found: back off this far from the open stop before each retry at lower current
    uint16_t home_ma_step;      // ... and lower the current by this much per retry (0 = do not retry)
    uint16_t home_ma_min;       // ... but not below this
    bool     home_closed;       // unused since 2026-11-25 (the closed end is always searched); kept so stored settings still load
    // Added 2026-11-24. Kept as a full 32-bit word with a marker, so a blob stored before it existed reads as "not set".
    uint32_t boot_home;         // BOOT_HOME_MAGIC | mode: 0 = off, 1 = find the closed end after power was lost while moving, 2 = at every power-up
    bool     boot_return;       // after the power-up search: true = go back to the position stored before the power went off, false = stay closed
    bool     close_tight;       // every full close ends with a run into the closed stop until the driver reports a stall; that point becomes 0 %
    float    close_win_rev;     // the final approach of a tight close starts this far above 0 %
    // Added 2026-11-26: the final approach has its own drive. Measured on the user's window: the search drive (750 mA,
    // 120 rpm) stalls in the last turns where the louvres press together, before the window is shut.
    uint16_t close_ma;          // motor current for the final approach
    uint8_t  close_thrs;        // stall sensitivity for the final approach; 0 = no stall detection, push the whole distance
    float    close_rpm;         // speed of the final approach
    float    close_push_rev;    // push this far below the counted 0 %; where the motor ends (stalled or skipping on the stop) is the new 0 %
    // Added 2026-12-01: position sensor board (possensor.c). Mode kept as a marked 32-bit word like boot_home.
    uint32_t ps_mode;           // PS_MAGIC | mode: 0 = off, 1 = read and show only, 2 = also correct the step count and stop a move that loses steps
    float    ps_tol_rev;        // measured and counted position further apart than this (motor turns) = steps lost
    float    ps_fit_mt;         // a reading is trusted when it lies within this of the recorded table (mT, rms per value)
    float    ps_cal_rpm;        // speed of the recording run
    uint16_t ps_poll_ms;        // reading interval
    uint8_t  ps_confirm;        // this many readings in a row must show the difference before anything is done
    uint8_t  ps_fit_pct;        // ... and within this share (%) of the reading's own strength: without a magnet nothing fits
} settings_t;

#define PS_MAGIC 0x50530000u
#define PS_MODE(c) (((c)->ps_mode & 0xFFFF0000u) == PS_MAGIC ? (c)->ps_mode & 3 : 0)
#define BOOT_HOME_MAGIC 0xB0070000u
#define BOOT_HOME_MODE(c) (((c)->boot_home & 0xFFFF0000u) == BOOT_HOME_MAGIC ? (c)->boot_home & 3 : 0)

esp_err_t settings_init(void);
settings_t *settings_get(void);
esp_err_t settings_save(void);

// Motor position persistence. The "moving" flag is set before every move and
// cleared when the final position is saved, so a power cut mid-move is detected.
int32_t settings_load_pos(bool *was_moving);
void settings_save_pos(int32_t pos);
void settings_mark_moving(void);
