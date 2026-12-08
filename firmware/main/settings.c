#include <stddef.h>
#include <string.h>
#include "settings.h"
#include "sdkconfig.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

// Own storage area: the full firmware keeps a different, longer settings record under "jalousie".
#define NVS_NS "jalbasic"

static const char *TAG = "settings";
static settings_t s_cfg;
static bool s_moving_flag;

static void set_defaults(settings_t *c)
{
    memset(c, 0, sizeof(*c));
    c->version = CFG_VERSION;
    c->run_ma = 500;
    c->hold_pct = 30;
    c->microsteps = 16;
    c->speed_rpm = 90;
    c->accel_rpm_s = 180;
    c->travel = 10 * 200 * 16;  // 10 revolutions until calibrated
    c->stealthchop = true;
    c->stall_thrs = 60;
    c->beep = true;
    c->button_hold_ms = 600;
    c->button_reset_ms = 5000;
    c->button_debounce_ms = 30;
    c->beep_hz = 4000;
    c->beep_ms = 60;
    c->beep_gap_ms = 100;
    c->fault_beep_ms = 300;
    c->commission_window_s = 300;
    c->report_ms = 1000;
    c->stop_wait_ms = 5000;
    c->fault_beeps = 3;
    c->stall_ignore_pct = 25;
    c->home_ma = 800;           // on the user's window: 600 mA stalls on the window load at 20 turns, 1000 mA never sees the stops (2026-11-23)
    c->home_thrs = 25;          // free-running load value 150..230 at 120 rpm / 800 mA; a stall is reported at 2 x this
    c->home_rpm = 120;
    c->home_backoff_rev = 0.5f;
    c->home_max_rev = 45;
    c->home_trim_rev = 1.0f;
    c->home_verify_tries = 3;
    c->home_retry_rev = 3.0f;
    c->home_ma_step = 100;
    c->home_ma_min = 300;
    c->home_closed = true;    // no longer a choice: the closed end is always searched
    c->boot_home = BOOT_HOME_MAGIC | 1;   // only when power was lost during a move (the count cannot be trusted then)
    c->boot_return = true;
    c->close_tight = false;     // plain close to the counted 0 %
    c->close_win_rev = 3.0f;
    c->close_ma = 1000;
    c->close_thrs = 0;          // no usable margin found on the user's window yet (2026-11-26)
    c->close_rpm = 60;
    c->close_push_rev = 1.0f;
#if CONFIG_JAL_POSITION_SENSOR
    c->ps_mode = PS_MAGIC | CONFIG_JAL_POSITION_SENSOR_MODE;
#else
    c->ps_mode = PS_MAGIC | 0;  // position sensor not built in
#endif
    c->ps_tol_rev = 1.0f;       // simulation 2026-12-01: 0.3 mm of carriage play alone reads up to 0.3 mm wrong
    c->ps_fit_mt = 5.0f;
    c->ps_fit_pct = 50;
    c->ps_cal_rpm = 30;
    c->ps_poll_ms = 50;
    c->ps_confirm = 3;
}

esp_err_t settings_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    set_defaults(&s_cfg);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "first boot, using defaults");
        return ESP_OK;
    }
    settings_t tmp;
    size_t len = sizeof(tmp);
    if (nvs_get_blob(h, "cfg", &tmp, &len) == ESP_OK && len == sizeof(tmp) && tmp.version == CFG_VERSION) {
        s_cfg = tmp;
    } else {
        ESP_LOGW(TAG, "no valid config stored, using defaults");
    }
    uint8_t mv = 0;
    nvs_get_u8(h, "moving", &mv);
    s_moving_flag = mv;
    nvs_close(h);
    return ESP_OK;
}

settings_t *settings_get(void) { return &s_cfg; }

static esp_err_t commit(esp_err_t (*fn)(nvs_handle_t, const void *), const void *arg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = fn(h, arg);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) ESP_LOGE(TAG, "NVS write failed: %s", esp_err_to_name(err));
    return err;
}

static esp_err_t w_cfg(nvs_handle_t h, const void *a) { return nvs_set_blob(h, "cfg", &s_cfg, sizeof(s_cfg)); }

esp_err_t settings_save(void) { return commit(w_cfg, NULL); }

int32_t settings_load_pos(bool *was_moving)
{
    int32_t pos = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "pos", &pos);
        nvs_close(h);
    }
    if (was_moving) *was_moving = s_moving_flag;
    return pos;
}

static esp_err_t w_pos(nvs_handle_t h, const void *a)
{
    esp_err_t err = nvs_set_i32(h, "pos", *(const int32_t *)a);
    return err == ESP_OK ? nvs_set_u8(h, "moving", 0) : err;
}

void settings_save_pos(int32_t pos)
{
    if (commit(w_pos, &pos) == ESP_OK) s_moving_flag = false;
}

static esp_err_t w_moving(nvs_handle_t h, const void *a) { return nvs_set_u8(h, "moving", 1); }

void settings_mark_moving(void)
{
    if (s_moving_flag) return;
    if (commit(w_moving, NULL) == ESP_OK) s_moving_flag = true;
}
