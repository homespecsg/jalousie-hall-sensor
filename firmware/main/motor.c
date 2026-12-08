#include <math.h>
#include <stdio.h>
#include "motor.h"
#include "board.h"
#include "io.h"
#include "possensor.h"
#include "settings.h"
#include "stepper.h"
#include "tmc2209.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"

static const char *TAG = "motor";
static TaskHandle_t s_task;
static volatile bool s_stalled;
static bool s_uncertain, s_driver_ok;
static int32_t s_saved_pos;
static uint32_t s_stall_ignore;
static void (*s_state_cb)(void);
enum { CAL_IDLE, CAL_CLOSING, CAL_OPENING, CAL_VERIFY, CAL_DONE, CAL_FAILED };
static volatile uint8_t s_cal_state;
static volatile bool s_cal_abort;
static volatile bool s_seek, s_mark, s_finding;   // closed-stop search state, see seek_run()
static char s_cal_msg[112];
static volatile bool s_closing, s_close_abort;  // a full close that ends on the stop is running
static bool s_tight;                            // standing on the closed stop since the last such close

static bool cal_busy(void) { return s_cal_state >= CAL_CLOSING && s_cal_state <= CAL_VERIFY; }

int32_t motor_steps_per_rev(void) { return MOTOR_FULL_STEPS_PER_REV * settings_get()->microsteps; }

float motor_pct(int32_t pos)
{
    int32_t travel = settings_get()->travel;
    return travel > 0 ? 100.0f * pos / travel : 0;
}

// DIAG rises on StallGuard or driver fault (over-temperature, short).
static void IRAM_ATTR diag_isr(void *arg)
{
    if (!stepper_running() || stepper_steps_since_start() < s_stall_ignore) return;
    stepper_halt();
    s_stalled = true;
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &hpw);
    if (hpw) portYIELD_FROM_ISR();
}

static void motor_task(void *arg)
{
    bool was_running = false;
    int64_t last_report = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
        bool running = stepper_running();
        int64_t now = esp_timer_get_time();
        if (running) {
            io_motor_led(true);
            if (!was_running || now - last_report > (int64_t)settings_get()->report_ms * 1000) {
                last_report = now;
                if (s_state_cb) s_state_cb();
            }
        } else {
            int32_t pos = stepper_position();
            if (was_running || pos != s_saved_pos) {
                io_motor_led(false);
                settings_save_pos(pos);
                if (s_uncertain && !cal_busy()) settings_mark_moving();  // the stored mark survives until the stop is found again
                if (cal_busy() || s_closing) {
                    // the limit search and the tight close stall on purpose: no fault beeps
                } else if (s_stalled) {
                    ESP_LOGW(TAG, "stall/driver fault, stopped at %ld", (long)pos);
                    io_beep_force(settings_get()->fault_beeps, settings_get()->fault_beep_ms);
                } else {
                    io_beep(pos > s_saved_pos ? 3 : 1, settings_get()->beep_ms);
                }
                s_saved_pos = pos;
                ESP_LOGI(TAG, "stopped at %ld (%.1f%%)", (long)pos, motor_pct(pos));
                if (s_state_cb) s_state_cb();
            }
        }
        was_running = running;
    }
}

static void start_move(int32_t target)
{
    s_stalled = false;
    s_tight = false;
    settings_mark_moving();  // no-op unless this starts a new move
    stepper_move_to(target);
    xTaskNotifyGive(s_task);
}

static int32_t clamp_travel(int32_t t)
{
    int32_t travel = settings_get()->travel;
    return t < 0 ? 0 : t > travel ? travel : t;
}

static void close_cancel(void);
static void close_start(void);
static void home_start(bool go_back);
static void tight_final(void);
static int32_t close_win(void);

// With the position sensor in charge and a good reading, the step count is simply set to the measured position.
static bool sensor_fix(void)
{
    int32_t p;
    if (stepper_running() || !possensor_position(&p, 0)) return false;
    stepper_set_position(p);
    s_uncertain = false;
    return true;
}

void motor_up(void)
{
    if (cal_busy()) return;
    close_cancel();
    start_move(settings_get()->travel);
}

void motor_down(void)
{
    if (s_seek) {  // looking for the closed stop: the user says it is here
        s_mark = true;
        stepper_stop();
        io_beep(1, settings_get()->beep_ms);
        return;
    }
    if (cal_busy() || s_closing) return;
    // Position not trustworthy (failed search, power lost in mid move, count below 0 %): "close" must not drive to a
    // counted position (user, 2026-11-26: both buttons moved the window up). Search for the closed stop instead.
    if ((s_uncertain || stepper_position() < -motor_steps_per_rev()) && !sensor_fix()) { home_start(false); return; }
    if (settings_get()->close_tight) close_start();
    else start_move(0);
}

void motor_stop(void)
{
    if (cal_busy()) s_cal_abort = true;
    if (s_closing) s_close_abort = true;
    stepper_stop();
}

void motor_goto_pct(float pct)
{
    if (cal_busy()) return;
    int32_t target = clamp_travel((int32_t)(pct / 100.0f * settings_get()->travel + 0.5f));
    if (target == 0) {
        // "go to 0 %" from the slider, Matter or a script is not the DOWN button: it must never mark the closed stop
        if (!cal_busy() && !s_closing) motor_down();
        return;
    }
    close_cancel();
    start_move(target);
}

void motor_jog(int32_t steps)
{
    if (cal_busy()) return;
    close_cancel();
    int32_t from = stepper_running() ? stepper_target() : stepper_position();
    start_move(from + steps);
}

static bool wait_idle(void)
{
    if (!stepper_running()) return true;
    stepper_stop();
    for (uint32_t i = 0; i < settings_get()->stop_wait_ms / 50 && stepper_running(); i++) vTaskDelay(pdMS_TO_TICKS(50));
    return !stepper_running();
}

esp_err_t motor_cal_closed(void)
{
    if (!wait_idle()) return ESP_ERR_TIMEOUT;
    stepper_set_position(0);
    s_saved_pos = 0;
    settings_save_pos(0);
    s_uncertain = false;
    ESP_LOGI(TAG, "closed position set");
    possensor_align();
    return ESP_OK;
}

esp_err_t motor_cal_open(void)
{
    if (!wait_idle()) return ESP_ERR_TIMEOUT;
    int32_t pos = stepper_position();
    if (pos <= 0) return ESP_ERR_INVALID_STATE;
    settings_t *c = settings_get();
    c->travel = pos;
    c->calibrated = true;
    s_uncertain = false;
    ESP_LOGI(TAG, "open position set, travel = %ld steps", (long)pos);
    return settings_save();
}

void motor_set_microsteps(uint8_t ms)
{
    settings_t *c = settings_get();
    if (ms == c->microsteps) return;
    wait_idle();
    // Keep the physical position and travel when the step resolution changes
    int32_t pos = (int64_t)stepper_position() * ms / c->microsteps;
    c->travel = (int64_t)c->travel * ms / c->microsteps;
    c->microsteps = ms;
    stepper_set_position(pos);
    s_saved_pos = pos;
    settings_save_pos(pos);
}

static void apply_drive(uint16_t ma, bool stealthchop, bool stall_detect, uint8_t thrs, float rpm)
{
    const settings_t *c = settings_get();
    tmc_config_t tc = {
        .run_ma = ma,
        .hold_pct = c->hold_pct,
        .microsteps = c->microsteps,
        .stealthchop = stealthchop,
        .invert_dir = c->invert_dir,
        .stall_detect = stall_detect,
        .stall_thrs = thrs,
    };
    s_driver_ok = tmc_apply(&tc) == ESP_OK;
    float spr = motor_steps_per_rev();
    stepper_set_profile(rpm / 60.0f * spr, c->accel_rpm_s / 60.0f * spr);
    s_stall_ignore = spr * c->stall_ignore_pct / 100;  // StallGuard reads false stalls while ramping up
    tmc_enable(true);
}

void motor_apply_settings(void)
{
    const settings_t *c = settings_get();
    if (cal_busy()) return;  // applied when the search ends
    apply_drive(c->run_ma, c->stealthchop, c->stall_detect, c->stall_thrs, c->speed_rpm);
}

/* ---------- automatic limit search ---------- */

// Run towards target and wait for the motor to stop. True if the stop was a stall.
static bool cal_run(int32_t target)
{
    start_move(target);
    vTaskDelay(pdMS_TO_TICKS(100));
    while (stepper_running()) vTaskDelay(pdMS_TO_TICKS(20));
    vTaskDelay(pdMS_TO_TICKS(300));  // let the motor task save the position, and the mechanics settle
    // A stall flagged while braking at the end of the allowed distance is not an end stop: the load reading
    // collapses during any ramp (this stored a bogus 58.7-turn travel on 2026-11-23).
    int32_t left = target - stepper_position();
    return s_stalled && (uint32_t)(left < 0 ? -left : left) > s_stall_ignore;
}

static void cal_fail(const char *why)
{
    if (why != s_cal_msg) snprintf(s_cal_msg, sizeof(s_cal_msg), "%s", why);
    ESP_LOGW(TAG, "limit search failed: %s", why);
    s_uncertain = true;
    settings_mark_moving();  // kept across a restart: the position is not to be trusted until the closed stop is found
    s_cal_state = CAL_FAILED;
    motor_apply_settings();
    io_beep_force(settings_get()->fault_beeps, settings_get()->fault_beep_ms);
}

// Search drive: StallGuard only works in StealthChop, and its load reading is only valid at steady speed (measured:
// it reads like a stall during the ramps), so stalls are ignored for the ramp distance plus half as much again.
static void cal_drive(uint16_t ma, bool detect)
{
    const settings_t *c = settings_get();
    apply_drive(ma, true, detect, c->home_thrs, c->home_rpm);
    uint32_t ramp = 1.5f * motor_steps_per_rev() * (c->home_rpm / 60.0f) * (c->home_rpm / 60.0f) / (2.0f * c->accel_rpm_s / 60.0f);
    if (ramp > s_stall_ignore) s_stall_ignore = ramp;
}

static bool cal_aborted(void)
{
    // Stopping a search is not a failure (user, 2026-11-26: the warning stayed on the page). The step count was not
    // changed by the search, so the position is as good as it was before; only the normal drive is restored.
    if (s_cal_abort && cal_busy()) {
        ESP_LOGW(TAG, "search stopped by the user");
        s_cal_msg[0] = 0;
        s_cal_state = CAL_IDLE;
        motor_apply_settings();
        if (s_state_cb) s_state_cb();
    }
    return s_cal_abort;
}

// User, 2026-11-26: the stall was not detected at the closed stop and the motor went on clicking. While the firmware
// is looking for the closed stop (s_seek), the DOWN button or a "down" command means "this is the stop": the motor
// stops and that position is taken as 0 %. During the back-off runs of the search (s_finding) DOWN is ignored.

static bool seek_run(int32_t target)
{
    s_mark = false;
    s_seek = true;
    bool found = cal_run(target);
    s_seek = false;
    if (s_mark) ESP_LOGW(TAG, "closed stop marked by the user (no stall detected)");
    return found || s_mark;
}

static int32_t s_drift;  // steps between the counted 0 % and the stop found by the last tight close (+ = the stop came early)

// Closed end by stall detection, used by the limit search and after a power-up (user, 2026-11-25: 0 % is always the
// detected stop, never set by hand). Opens a little first: a stall is only recognised at steady speed, so the motor
// needs a run-up (started on the stop, it would skip for the whole give-up distance). On a miss the current is
// lowered step by step. Then the stop is approached again: the real stop stalls at the same place (within a turn);
// a stall from the window load alone is passed and the search goes on. Leaves the position at 0 on the stop.
static bool find_closed(uint16_t *pma, int *moved_on, const char *what)
{
    settings_t *c = settings_get();
    int32_t spr = motor_steps_per_rev();
    int32_t max = lroundf(c->home_max_rev * spr), retry = lroundf(c->home_retry_rev * spr);
    uint16_t ma = *pma;
    *moved_on = 0;
    bool ok = false;
    s_finding = true;

    cal_drive(ma, false);
    if (retry < 2 * (int32_t)s_stall_ignore) retry = 2 * s_stall_ignore;
    int32_t extra = s_stall_ignore + spr;
    cal_run(stepper_position() + retry);
    if (cal_aborted()) goto end;
    cal_drive(ma, true);
    bool found = seek_run(stepper_position() - max);
    if (cal_aborted()) goto end;
    while (!found) {  // ran the whole give-up distance: it is skipping against the stop, try again with less current
        if (!c->home_ma_step || ma < c->home_ma_min + c->home_ma_step) {
            snprintf(s_cal_msg, sizeof(s_cal_msg), "%s: no stall found while closing, down to %u mA", what, ma);
            cal_fail(s_cal_msg);
            goto end;
        }
        ma -= c->home_ma_step;
        ESP_LOGW(TAG, "no stall detected, trying %u mA", ma);
        cal_drive(ma, false);
        cal_run(stepper_position() + retry);
        if (cal_aborted()) goto end;
        cal_drive(ma, true);
        found = seek_run(stepper_position() - retry - extra);
        if (cal_aborted()) goto end;
    }
    for (int pass = 0; pass < c->home_verify_tries && !s_mark; pass++) {  // a stop marked by the user needs no confirming
        int32_t p1 = stepper_position();
        cal_drive(ma, false);
        cal_run(p1 + retry);
        if (cal_aborted()) goto end;
        cal_drive(ma, true);
        bool again = seek_run(p1 - max);
        if (cal_aborted()) goto end;
        if (!again) { snprintf(s_cal_msg, sizeof(s_cal_msg), "%s: closed stop lost on the check run", what); cal_fail(s_cal_msg); goto end; }
        if (s_mark || stepper_position() > p1 - spr) break;  // same place: this is the stop
        (*moved_on)++;
        if (pass == c->home_verify_tries - 1) {
            snprintf(s_cal_msg, sizeof(s_cal_msg), "%s: stall position keeps moving, closed stop not confirmed", what);
            cal_fail(s_cal_msg);
            goto end;
        }
    }
    if (ma != c->home_ma) { c->home_ma = ma; settings_save(); }
    *pma = ma;
    stepper_set_position(0);
    s_drift = 0;
    ok = true;
end:
    s_finding = false;
    return ok;
}

static void cal_task(void *arg)
{
    settings_t *c = settings_get();
    int32_t spr = motor_steps_per_rev();
    int32_t max = lroundf(c->home_max_rev * spr), back = lroundf(c->home_backoff_rev * spr);
    uint16_t ma = c->home_ma;
    ESP_LOGI(TAG, "limit search: %u mA, %.0f rpm, SGTHRS %u, back-off %.2f rev, give up after %.0f rev",
             ma, c->home_rpm, c->home_thrs, c->home_backoff_rev, c->home_max_rev);

    int moved_on;
    if (!find_closed(&ma, &moved_on, "limit search")) goto out;  // 0 % = the closed stop itself
    if (c->close_tight) {
        apply_drive(c->run_ma, c->stealthchop, false, 0, c->speed_rpm);
        cal_run(close_win());
        if (cal_aborted()) goto out;
        tight_final();
        if (cal_aborted()) goto out;
    }

    s_cal_state = CAL_OPENING;
    cal_drive(ma, true);
    bool found = cal_run(stepper_position() + max);
    if (cal_aborted()) goto out;
    bool lost = !found;
    if (lost) {
        // No stall within the give-up distance: the motor is now skipping against the open stop and the step count
        // is wrong. Lower the current step by step (user, 2026-11-23): back off, approach the stop again, until the
        // stall is detected. 'extra' keeps the stop well before the end of the move, where a stall would not count.
        int32_t retry = lroundf(c->home_retry_rev * spr), extra = s_stall_ignore + spr;
        if (retry < 2 * (int32_t)s_stall_ignore) retry = 2 * s_stall_ignore;
        while (!found) {
            if (!c->home_ma_step || ma < c->home_ma_min + c->home_ma_step) {
                snprintf(s_cal_msg, sizeof(s_cal_msg), "no stall found while opening, down to %u mA", ma);
                cal_fail(s_cal_msg);
                goto out;
            }
            ma -= c->home_ma_step;
            ESP_LOGW(TAG, "no stall detected, trying %u mA", ma);
            cal_drive(ma, false);
            cal_run(stepper_position() - retry);
            if (cal_aborted()) goto out;
            cal_drive(ma, true);
            found = cal_run(stepper_position() + retry + extra);
            if (cal_aborted()) goto out;
        }
        c->home_ma = ma;  // start here next time
        settings_save();
        if (!c->calibrated) {
            snprintf(s_cal_msg, sizeof(s_cal_msg), "open stall found at %u mA (saved). Run the limit search again", ma);
            cal_fail(s_cal_msg);
            goto out;
        }
        stepper_set_position(c->travel + back);  // the open stop is where the last calibration had it
    }
    int32_t travel = stepper_position() - back;
    ESP_LOGI(TAG, "open end found at %.2f rev", (float)(travel + back) / spr);
    if (travel < spr) { cal_fail("ends less than 1 turn apart: stall setting too sensitive?"); goto out; }

    // Check run (user, 2026-11-23): drive the whole travel between the limits. A limit that stalls again is pulled
    // in by home_trim_rev and the check starts over. Closing ends on the stop (0 %): a stall there is expected and
    // does not count (cal_run ignores one that close to the target).
    s_cal_state = CAL_VERIFY;
    int32_t trim = lroundf(c->home_trim_rev * spr);
    int trims = 0;
    bool clean = c->home_verify_tries == 0;
    cal_run(travel);  // off the open stop (too short a move for a stall to count)
    for (int pass = 0; pass < c->home_verify_tries && !clean && travel >= spr; pass++) {
        cal_drive(ma, true);
        bool down = cal_run(0);
        if (cal_aborted()) goto out;
        if (down) {  // raise the closed limit: everything shifts down by the trim
            ESP_LOGW(TAG, "check run stalled closing at %.2f rev", (float)stepper_position() / spr);
            stepper_set_position(stepper_position() - trim);
            travel -= trim;
            trims++;
            continue;
        }
        cal_drive(ma, true);
        bool up = cal_run(travel);
        if (cal_aborted()) goto out;
        if (up) {
            ESP_LOGW(TAG, "check run stalled opening at %.2f rev", (float)stepper_position() / spr);
            travel -= trim;
            trims++;
        } else {
            clean = true;
        }
    }
    if (!clean) {
        snprintf(s_cal_msg, sizeof(s_cal_msg), "still stalls inside the limits after %d trim(s), last at %.1f turns",
                 trims, (float)stepper_position() / spr);
        cal_fail(s_cal_msg);
        goto out;
    }

    c->travel = travel;
    c->calibrated = true;
    s_uncertain = false;
    settings_save();
    apply_drive(c->run_ma, c->stealthchop, c->stall_detect, c->stall_thrs, c->speed_rpm);
    if (stepper_position() != travel) cal_run(travel);
    possensor_align();  // the search has moved 0 %: the sensor table keeps its place on the mechanics
    int n = snprintf(s_cal_msg, sizeof(s_cal_msg), "travel %.2f turns at %u mA", (float)travel / spr, ma);
    if (lost) n += snprintf(s_cal_msg + n, sizeof(s_cal_msg) - n, " (current lowered, old limits kept)");
    if (c->home_verify_tries && n < (int)sizeof(s_cal_msg)) snprintf(s_cal_msg + n, sizeof(s_cal_msg) - n, ", check ok, %d trim(s)", trims);
    s_cal_state = CAL_DONE;
    ESP_LOGI(TAG, "limit search done, %s", s_cal_msg);
    if (s_state_cb) s_state_cb();
out:
    vTaskDelete(NULL);
}

esp_err_t motor_cal_auto(void)
{
    if (cal_busy()) return ESP_ERR_INVALID_STATE;
    if (!wait_idle()) return ESP_ERR_TIMEOUT;
    s_cal_abort = false;
    s_cal_msg[0] = 0;
    s_cal_state = CAL_CLOSING;
    if (xTaskCreate(cal_task, "autocal", 4096, NULL, 4, NULL) != pdPASS) {
        s_cal_state = CAL_IDLE;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ---------- full close onto the stop ---------- */

static uint32_t search_ramp(void)  // distance over which a stall cannot be recognised after a start, see cal_drive()
{
    const settings_t *c = settings_get();
    return 1.5f * motor_steps_per_rev() * (c->home_rpm / 60.0f) * (c->home_rpm / 60.0f) / (2.0f * c->accel_rpm_s / 60.0f);
}

// Final approach of a tight close, from close_win_rev above 0 %: own current and speed (the search drive is too weak to
// press the louvres shut), on to close_push_rev below the counted 0 %. It ends on a detected stall, on DOWN, or after
// the whole distance with the motor skipping on the stop; in each case that place is the new 0 %.
static void tight_final(void)
{
    const settings_t *c = settings_get();
    int32_t spr = motor_steps_per_rev(), push = lroundf(c->close_push_rev * spr);
    apply_drive(c->close_ma, true, c->close_thrs > 0, c->close_thrs, c->close_rpm);
    uint32_t ramp = 1.5f * spr * (c->close_rpm / 60.0f) * (c->close_rpm / 60.0f) / (2.0f * c->accel_rpm_s / 60.0f);
    if (ramp > s_stall_ignore) s_stall_ignore = ramp;
    bool felt = seek_run(-push);
    if (s_close_abort || s_cal_abort) return;
    // With the position sensor in charge, the place where the motor ended is measured, not assumed to be the stop:
    // a stall short of the stop (dry screw, 2026-11-27) then shows as a window that is not at 0 %.
    int32_t counted = stepper_position();
    vTaskDelay(pdMS_TO_TICKS(3 * c->ps_poll_ms));
    if (sensor_fix()) {
        s_drift = counted - stepper_position();
    } else {
        s_drift = felt ? counted : -push;
        stepper_set_position(0);
    }
    s_uncertain = false;
    s_tight = true;
    ESP_LOGI(TAG, "closed tight (%s), drift %+.2f turns", felt ? "stall felt" : "pushed the whole distance", (float)s_drift / spr);
}

static int32_t close_win(void)
{
    int32_t win = lroundf(settings_get()->close_win_rev * motor_steps_per_rev());
    if (win < 2 * (int32_t)search_ramp()) win = 2 * search_ramp();  // run-up
    return win;
}

// User, 2026-11-24: closing must end on the stop so the window is shut tight. The move goes to close_win_rev above
// 0 % with the normal drive, then on with tight_final().
static void close_task(void *arg)
{
    const settings_t *c = settings_get();
    int32_t win = close_win();
    bool done = false;

    if (stepper_position() != win || stepper_running()) {
        cal_run(win);
        if (s_close_abort) goto out;
        if (stepper_position() != win) {  // stopped on the way by the normal stall detection
            io_beep_force(c->fault_beeps, c->fault_beep_ms);
            goto out;
        }
    }
    tight_final();
    done = !s_close_abort;
    if (done && s_cal_state == CAL_FAILED) s_cal_state = CAL_IDLE;
out:
    motor_apply_settings();
    vTaskDelay(pdMS_TO_TICKS(250));  // the motor task stores the new position
    if (!done) s_tight = false;
    else io_beep(1, c->beep_ms);
    s_closing = false;
    if (s_state_cb) s_state_cb();
    vTaskDelete(NULL);
}

static void close_start(void)
{
    if (s_tight && !stepper_running() && stepper_position() == 0) return;  // already on the stop
    s_close_abort = false;
    s_closing = true;
    if (xTaskCreate(close_task, "close", 4096, NULL, 4, NULL) != pdPASS) {
        s_closing = false;
        start_move(0);
    }
}

// A new command while closing: end the close first (it restores the normal drive), then the caller starts its move.
static void close_cancel(void)
{
    if (!s_closing) return;
    s_close_abort = true;
    stepper_stop();
    for (uint32_t i = 0; i < settings_get()->stop_wait_ms / 20 + 50 && s_closing; i++) vTaskDelay(pdMS_TO_TICKS(20));
}

/* ---------- closed end after a power-up ---------- */

static int32_t s_boot_pos;
static bool s_boot_return;

// With the power off nothing holds the motor and nothing counts steps, so the stored position can be wrong
// (user, 2026-11-24: window half open after a restart while the firmware showed 0 %). Close until the driver
// reports a stall, take that as the closed end, then go back to the stored position. The open limit keeps its
// distance (travel) from the closed end.
static void boot_home_task(void *arg)
{
    settings_t *c = settings_get();
    uint16_t ma = c->home_ma;
    int moved_on;
    ESP_LOGI(TAG, "power-up: searching for the closed end, %u mA, %.0f rpm, SGTHRS %u", ma, c->home_rpm, c->home_thrs);
    if (!find_closed(&ma, &moved_on, "power-up")) goto out;  // 0 % = the closed stop itself
    s_uncertain = false;
    if (c->close_tight) {  // the search drive stops where the louvres start to press together: finish like every close
        apply_drive(c->run_ma, c->stealthchop, false, 0, c->speed_rpm);
        cal_run(close_win());
        if (cal_aborted()) goto out;
        tight_final();
        if (cal_aborted()) goto out;
    }
    apply_drive(c->run_ma, c->stealthchop, c->stall_detect, c->stall_thrs, c->speed_rpm);
    vTaskDelay(pdMS_TO_TICKS(250));
    s_tight = true;
    snprintf(s_cal_msg, sizeof(s_cal_msg), "closed end found after power-up at %u mA%s", ma, moved_on ? " (a false stall on the way was passed)" : "");
    s_cal_state = CAL_DONE;
    ESP_LOGI(TAG, "%s", s_cal_msg);
    if (s_boot_return && s_boot_pos > 0) start_move(clamp_travel(s_boot_pos));
    else if (s_state_cb) s_state_cb();
out:
    vTaskDelete(NULL);
}

static void home_start(bool go_back)
{
    if (!s_driver_ok) { ESP_LOGW(TAG, "closed-stop search skipped: motor driver not answering"); return; }
    s_boot_pos = s_saved_pos;
    s_boot_return = go_back;
    s_cal_abort = false;
    s_cal_msg[0] = 0;
    s_cal_state = CAL_CLOSING;
    if (xTaskCreate(boot_home_task, "boothome", 4096, NULL, 4, NULL) != pdPASS) s_cal_state = CAL_IDLE;
}

void motor_boot_home(void)
{
    const settings_t *c = settings_get();
    uint32_t mode = BOOT_HOME_MODE(c);
    esp_reset_reason_t why = esp_reset_reason();
    bool power_up = why == ESP_RST_POWERON || why == ESP_RST_BROWNOUT;  // not after an update or a software restart: the count is still right then
    // Position sensor in charge: it knows where the carriage is, no search needed (waits for its first reading).
    int32_t p;
    if (possensor_position(&p, PS_BOOT_WAIT_MS)) {
        ESP_LOGI(TAG, "power-up: position from the sensor, %ld (stored %ld)", (long)p, (long)s_saved_pos);
        stepper_set_position(p);
        s_saved_pos = p;
        settings_save_pos(p);
        s_uncertain = false;
        if (s_state_cb) s_state_cb();
        return;
    }
    if (!(mode == 2 && power_up) && !(mode >= 1 && s_uncertain)) return;
    // user's choice (2026-11-25): stay closed, or go back to the last stored position. A position marked as not
    // trustworthy is not gone back to.
    home_start(c->boot_return && !s_uncertain);
}

void motor_init(void)
{
    xTaskCreate(motor_task, "motor", 4096, NULL, 5, &s_task);
    tmc_init();
    stepper_init(s_task);

    s_saved_pos = settings_load_pos(&s_uncertain);
    stepper_set_position(s_saved_pos);
    {
        int32_t spr = motor_steps_per_rev();
        if (s_saved_pos < -spr || s_saved_pos > settings_get()->travel + spr) {
            ESP_LOGW(TAG, "stored position %ld is outside the travel", (long)s_saved_pos);
            s_uncertain = true;
        }
    }
    if (s_uncertain) ESP_LOGW(TAG, "position may be wrong: the closed stop is searched before it is used");
    motor_apply_settings();

    gpio_config_t diag = {
        .pin_bit_mask = BIT64(PIN_DIAG),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&diag));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_DIAG, diag_isr, NULL));
    ESP_LOGI(TAG, "position %ld / %ld (%.1f%%)", (long)s_saved_pos, (long)settings_get()->travel,
             motor_pct(s_saved_pos));
}

void motor_get_status(motor_status_t *st)
{
    const settings_t *c = settings_get();
    st->pos = stepper_position();
    st->moving = stepper_running();
    st->target = st->moving ? stepper_target() : st->pos;
    if (s_closing) st->target = 0;  // a tight close runs via intermediate targets; to the outside it is a move to 0 %
    st->travel = c->travel;
    st->calibrated = c->calibrated;
    st->uncertain = s_uncertain;
    st->stalled = s_stalled;
    st->driver_ok = s_driver_ok;
    st->cal_state = s_cal_state;
    st->cal_msg = s_cal_msg;
    st->drift = s_drift;
    st->seeking = s_seek;
}

void motor_set_state_cb(void (*cb)(void)) { s_state_cb = cb; }

bool motor_sweep(int32_t target, float rpm)
{
    const settings_t *c = settings_get();
    if (cal_busy() || s_closing || !wait_idle()) return false;
    apply_drive(c->run_ma, c->stealthchop, false, 0, rpm);
    cal_run(target);
    motor_apply_settings();
    return stepper_position() == target;
}

int motor_sensor_mismatch(int32_t sensed)
{
    if (cal_busy() || s_closing) return 0;  // the searches and the tight close push against the stops on purpose
    if (stepper_running()) {
        s_stalled = true;                   // reported like a stall: fault beeps, "stalled" in the status
        stepper_halt();
        xTaskNotifyGive(s_task);
        return 1;                           // the count is corrected by the next call, at standstill
    }
    stepper_set_position(sensed);
    s_saved_pos = sensed;
    settings_save_pos(sensed);
    s_uncertain = false;
    s_tight = false;
    if (s_state_cb) s_state_cb();
    return 2;
}

bool motor_down_marks_stop(void) { return s_seek || s_finding; }
