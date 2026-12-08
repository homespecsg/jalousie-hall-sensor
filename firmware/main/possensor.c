#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "possensor.h"
#include "board.h"
#include "motor.h"
#include "settings.h"
#include "stepper.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

static const char *TAG = "possensor";

// TMAG5273 registers (TI SLYS045C)
#define R_DEVICE_CONFIG_1 0x00
#define R_DEVICE_CONFIG_2 0x01
#define R_SENSOR_CONFIG_1 0x02
#define R_SENSOR_CONFIG_2 0x03
#define R_T_CONFIG        0x07
#define R_INT_CONFIG_1    0x08
#define R_MANUFACTURER_ID 0x0E   // two bytes: 49h, 54h
#define R_X_MSB_RESULT    0x12   // X, Y, Z as 16-bit two's complement, then CONV_STATUS
#define R_CONV_STATUS     0x18
#define CONV_POR          0x10   // set after a power-on reset: the chip has lost its configuration
#define CONV_DIAG         0x02
#define CONV_RESULT       0x01

#define DIMS      (PS_SENSORS * 3)
#define POINTS    128                        // table entries over the travel
#define TAB_MAGIC 0x31305350u                // "PS01"
#define MT_PER_LSB (PS_RANGE_MT / 32768.0f)

typedef struct {
    uint32_t magic;
    uint16_t points;
    uint8_t microsteps;      // step resolution the table was recorded with
    uint8_t mask;            // sensors that were present when it was recorded
    int32_t span;            // steps from the first to the last entry
    int16_t v[POINTS][DIMS];
} ps_table_t;

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_mux, s_dev;
static bool s_bus_ok, s_present[PS_SENSORS];
static int16_t s_raw[PS_SENSORS][3];
static ps_table_t s_tab;
static bool s_have_tab, s_ref;
static int32_t s_origin;                     // step count (in table resolution) at the first table entry
static volatile bool s_valid;
static volatile float s_fit, s_tpos;
static volatile int32_t s_pos, s_diff;
static volatile int64_t s_stamp;             // time of the last complete reading
static volatile uint8_t s_rec;
static char s_msg[120];
static uint32_t s_stops, s_fixes, s_errors;
static int32_t (*s_sum)[DIMS];               // recording run: sums per table entry
static uint16_t *s_cnt;
static volatile int32_t s_maxdiff;           // check run: largest difference seen

static bool rec_busy(void) { return s_rec >= 1 && s_rec <= 3; }

/* ---------- I2C ---------- */

static esp_err_t wr(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(s_dev, b, 2, PS_I2C_TIMEOUT_MS);
}

static esp_err_t rd(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, PS_I2C_TIMEOUT_MS);
}

// Sensor n (0..3, counted from the connector) sits on channel 3 - n of the switch (see ../../pos-sensor/README.md).
static esp_err_t mux_select(int n)
{
    uint8_t ch = 1 << (PS_SENSORS - 1 - n);
    return i2c_master_transmit(s_mux, &ch, 1, PS_I2C_TIMEOUT_MS);
}

static bool bus_start(void)
{
    if (!s_bus) {
        i2c_master_bus_config_t bc = {
            .i2c_port = PS_I2C_PORT,
            .sda_io_num = PIN_I2C_SDA,
            .scl_io_num = PIN_I2C_SCL,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,   // on top of the 4.7k on the main board
        };
        if (i2c_new_master_bus(&bc, &s_bus) != ESP_OK) { s_bus = NULL; return false; }
        i2c_device_config_t mc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = PS_MUX_ADDR, .scl_speed_hz = PS_I2C_HZ};
        i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = PS_HALL_ADDR, .scl_speed_hz = PS_I2C_HZ};
        if (i2c_master_bus_add_device(s_bus, &mc, &s_mux) != ESP_OK || i2c_master_bus_add_device(s_bus, &dc, &s_dev) != ESP_OK) return false;
    }
    return s_mux && s_dev && i2c_master_probe(s_bus, PS_MUX_ADDR, PS_I2C_TIMEOUT_MS) == ESP_OK;
}

// Continuous conversion of X, Y and Z, +-80 mT, 16 samples averaged, magnet temperature coefficient of NdFeB
// compensated, low-noise mode. The interrupt pin is tied to ground on the board, so it must be masked.
static bool sensor_setup(int n)
{
    uint8_t id[2];
    if (mux_select(n) != ESP_OK || rd(R_MANUFACTURER_ID, id, 2) != ESP_OK || id[0] != 0x49 || id[1] != 0x54) return false;
    return wr(R_INT_CONFIG_1, 0x01) == ESP_OK &&
           wr(R_DEVICE_CONFIG_1, (1 << 5) | (4 << 2)) == ESP_OK &&
           wr(R_SENSOR_CONFIG_1, 0x70) == ESP_OK &&
           wr(R_SENSOR_CONFIG_2, PS_RANGE_MT > 40 ? 0x03 : 0x00) == ESP_OK &&
           wr(R_T_CONFIG, 0x00) == ESP_OK &&
           wr(R_CONV_STATUS, CONV_POR) == ESP_OK &&
           wr(R_DEVICE_CONFIG_2, 0x10 | 0x02) == ESP_OK;
}

static void probe(void)
{
    s_bus_ok = bus_start();
    int found = 0;
    for (int n = 0; n < PS_SENSORS; n++) {
        if (!s_bus_ok) s_present[n] = false;
        else if (!s_present[n]) s_present[n] = sensor_setup(n);   // sensors that already run are left alone
        found += s_present[n];
    }
    if (s_bus_ok) ESP_LOGI(TAG, "sensor board found, %d of %d sensors answer", found, PS_SENSORS);
}

// Read every sensor that is present. False if one of those in 'need' gave no fresh result.
static bool read_all(uint8_t need)
{
    bool ok = true;
    for (int n = 0; n < PS_SENSORS; n++) {
        uint8_t b[7];
        bool got = s_present[n] && mux_select(n) == ESP_OK && rd(R_X_MSB_RESULT, b, 7) == ESP_OK;
        if (got && (b[6] & CONV_POR)) {      // the chip restarted (supply dip, cable replugged): configure it again
            ESP_LOGW(TAG, "sensor %d restarted", n + 1);
            s_present[n] = sensor_setup(n);
            got = false;
        }
        if (got && (b[6] & (CONV_DIAG | CONV_RESULT)) != CONV_RESULT) got = false;
        if (got) {
            for (int a = 0; a < 3; a++) s_raw[n][a] = (int16_t)((b[2 * a] << 8) | b[2 * a + 1]);
        } else if (s_present[n]) {
            s_errors++;
        }
        if (!got && (need & (1 << n))) ok = false;
    }
    return ok;
}

/* ---------- table ---------- */

static int32_t to_tab(int32_t steps) { return (int64_t)steps * s_tab.microsteps / settings_get()->microsteps; }
static int32_t to_steps(float tab) { return lroundf(tab * settings_get()->microsteps / s_tab.microsteps); }

// Nearest point on the recorded curve (straight pieces between the table entries). Returns the place along the table
// in steps of the table's resolution and how far the reading is from the curve (rms per value, mT).
static void match(float *tpos, float *fit)
{
    float best = INFINITY, bpos = 0;
    int nd = 0, last = s_tab.points - 2;
    for (int n = 0; n < PS_SENSORS; n++) nd += (s_tab.mask >> n & 1) * 3;
    for (int i = 0; i <= last; i++) {
        const int16_t *a = s_tab.v[i], *b = s_tab.v[i + 1];
        float dd = 0, md = 0;
        for (int k = 0; k < DIMS; k++) {
            if (!(s_tab.mask >> (k / 3) & 1)) continue;
            float d = b[k] - a[k], e = s_raw[k / 3][k % 3] - a[k];
            dd += d * d;
            md += e * d;
        }
        float t = dd > 0 ? md / dd : 0;
        float lo = i == 0 ? -PS_OVERRUN : 0, hi = i == last ? 1 + PS_OVERRUN : 1;   // a little past either end is followed
        t = t < lo ? lo : t > hi ? hi : t;
        float err = 0;
        for (int k = 0; k < DIMS; k++) {
            if (!(s_tab.mask >> (k / 3) & 1)) continue;
            float r = s_raw[k / 3][k % 3] - a[k] - t * (b[k] - a[k]);
            err += r * r;
        }
        if (err < best) { best = err; bpos = i + t; }
    }
    *tpos = bpos * s_tab.span / (s_tab.points - 1);
    *fit = nd ? sqrtf(best / nd) * MT_PER_LSB : INFINITY;
}

static void nvs_put(bool table, bool origin)
{
    nvs_handle_t h;
    if (nvs_open("jalousie", NVS_READWRITE, &h) != ESP_OK) return;
    esp_err_t err = ESP_OK;
    if (table) err = s_have_tab ? nvs_set_blob(h, "pstab", &s_tab, sizeof(s_tab)) : nvs_erase_key(h, "pstab");
    if (origin && (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND)) err = s_ref ? nvs_set_i32(h, "psorg", s_origin) : nvs_erase_key(h, "psorg");
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) err = nvs_commit(h);
    if (err != ESP_OK) ESP_LOGE(TAG, "storing the table failed: %s", esp_err_to_name(err));
    nvs_close(h);
}

static void nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("jalousie", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(s_tab);
    s_have_tab = nvs_get_blob(h, "pstab", &s_tab, &len) == ESP_OK && len == sizeof(s_tab) && s_tab.magic == TAB_MAGIC &&
                 s_tab.points == POINTS && s_tab.microsteps && s_tab.span > 0;
    s_ref = s_have_tab && nvs_get_i32(h, "psorg", &s_origin) == ESP_OK;
    nvs_close(h);
}

/* ---------- reading task ---------- */

static bool fresh(void)
{
    return esp_timer_get_time() - s_stamp < (int64_t)(3 * settings_get()->ps_poll_ms + 100) * 1000;
}

static void ps_task(void *arg)
{
    int64_t last_probe = 0;
    int over = 0;
    for (;;) {
        const settings_t *c = settings_get();
        uint8_t mode = PS_MODE(c);
        if (!mode) {
            s_valid = false;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        int have = 0;
        for (int n = 0; n < PS_SENSORS; n++) have += s_present[n];
        int64_t now = esp_timer_get_time();
        if ((!s_bus_ok || have < PS_SENSORS) && now - last_probe > PS_PROBE_MS * 1000LL) {   // board not there (yet), or a sensor missing
            last_probe = now;
            probe();
        }
        if (!s_bus_ok) {
            s_valid = false;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        int32_t p0 = stepper_position();
        uint8_t need = s_rec == 2 ? (1 << PS_SENSORS) - 1 : s_have_tab ? s_tab.mask : 0;
        bool ok = read_all(need);
        int32_t at = p0 + (stepper_position() - p0) / 2;   // the count in the middle of the reading
        if (ok) s_stamp = esp_timer_get_time();

        if (s_rec == 2 && s_sum) {   // recording run: collect the reading under the table entry the count is nearest to
            int32_t travel = c->travel;
            int i = travel > 0 ? (int)lroundf((float)at / travel * (POINTS - 1)) : -1;
            if (i >= 0 && i < POINTS && ok && s_cnt[i] < 60000) {   // only complete, fresh readings of all four
                for (int k = 0; k < DIMS; k++) s_sum[i][k] += s_raw[k / 3][k % 3];
                s_cnt[i]++;
            }
        } else if (s_have_tab && ok) {
            float tpos, fit;
            match(&tpos, &fit);
            int32_t pos = to_steps(s_origin + tpos);
            s_tpos = tpos;
            s_fit = fit;
            s_pos = pos;
            s_diff = pos - at;
            // Trusted when it lies close to the recorded curve, both in mT and against its own strength: with the
            // magnet gone every value is near zero, which is "close" to the weak parts of the table in mT alone.
            float sq = 0;
            int nd = 0;
            for (int k = 0; k < DIMS; k++) {
                if (!(s_tab.mask >> (k / 3) & 1)) continue;
                float m = s_raw[k / 3][k % 3] * MT_PER_LSB;
                sq += m * m;
                nd++;
            }
            s_valid = fit <= c->ps_fit_mt && nd && fit <= c->ps_fit_pct / 100.0f * sqrtf(sq / nd);
            int32_t ad = labs(pos - at);
            if (s_rec == 3 && s_valid && ad > s_maxdiff) s_maxdiff = ad;
            // Steps lost: the measured position is away from the counted one for several readings in a row.
            if (mode == 2 && s_ref && s_valid && !rec_busy() && ad > lroundf(c->ps_tol_rev * motor_steps_per_rev())) {
                if (++over >= c->ps_confirm) {
                    over = 0;
                    int r = motor_sensor_mismatch(pos);
                    if (r == 1) { s_stops++; ESP_LOGW(TAG, "steps lost: counted %ld, measured %ld, motor stopped", (long)at, (long)pos); }
                    if (r == 2) { s_fixes++; ESP_LOGW(TAG, "step count corrected from %ld to %ld", (long)at, (long)pos); }
                }
            } else {
                over = 0;
            }
        } else {
            s_valid = false;
        }
        vTaskDelay(pdMS_TO_TICKS(c->ps_poll_ms));
    }
}

bool possensor_position(int32_t *pos, uint32_t wait_ms)
{
    const settings_t *c = settings_get();
    if (PS_MODE(c) != 2 || !s_have_tab || !s_ref || rec_busy()) return false;
    for (uint32_t t = 0;; t += 20) {
        if (fresh() && s_valid) { *pos = s_pos; return true; }
        if (t >= wait_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void possensor_align(void)
{
    if (!s_have_tab) return;
    vTaskDelay(pdMS_TO_TICKS(3 * settings_get()->ps_poll_ms + 50));   // a reading taken after the count was changed
    if (fresh() && s_valid) {
        s_origin = to_tab(stepper_position()) - lroundf(s_tpos);
        s_ref = true;
        ESP_LOGI(TAG, "table aligned to the new step count");
    } else {
        s_ref = false;   // no trustworthy reading here: the table's place is unknown until it is recorded again
        ESP_LOGW(TAG, "step count redefined without a valid reading: record the sensor table again");
    }
    nvs_put(false, true);
}

/* ---------- recording run ---------- */

static void rec_fail(const char *why)
{
    snprintf(s_msg, sizeof(s_msg), "%s", why);
    ESP_LOGW(TAG, "recording failed: %s", why);
    s_rec = 5;
}

static void rec_task(void *arg)
{
    const settings_t *c = settings_get();
    int32_t start = stepper_position(), travel = c->travel;
    s_sum = calloc(POINTS, sizeof(*s_sum));
    s_cnt = calloc(POINTS, sizeof(*s_cnt));
    if (!s_sum || !s_cnt) { rec_fail("out of memory"); goto out; }

    if (!motor_sweep(0, c->speed_rpm)) { rec_fail("stopped before reaching 0 %"); goto out; }
    s_rec = 2;
    bool done = motor_sweep(travel, c->ps_cal_rpm);
    s_rec = 3;   // stop collecting
    if (!done) { rec_fail("stopped before reaching 100 %"); goto out; }

    // Averages. Entries without a reading are filled from their neighbours; too many of them means the run was too
    // fast for the reading interval.
    int empty = 0;
    for (int i = 0; i < POINTS; i++) empty += s_cnt[i] == 0;
    if (empty > POINTS / 10) { rec_fail("too few readings: lower the recording speed or the reading interval"); goto out; }
    ps_table_t *t = &s_tab;
    s_have_tab = false;
    memset(t, 0, sizeof(*t));
    t->magic = TAB_MAGIC;
    t->points = POINTS;
    t->microsteps = c->microsteps;
    t->mask = (1 << PS_SENSORS) - 1;
    t->span = travel;
    for (int i = 0; i < POINTS; i++) {
        int j = i;
        for (int d = 1; s_cnt[j] == 0 && d < POINTS; d++) j = (i - d >= 0 && s_cnt[i - d]) ? i - d : (i + d < POINTS && s_cnt[i + d]) ? i + d : i;
        for (int k = 0; k < DIMS; k++) t->v[i][k] = s_cnt[j] ? s_sum[j][k] / s_cnt[j] : 0;
    }
    // What the magnet gives: the strongest value anywhere, and the weakest "best sensor" along the travel.
    int peak = 0, weakest = 32767;
    for (int i = 0; i < POINTS; i++) {
        int m = 0;
        for (int k = 0; k < DIMS; k++) if (abs(t->v[i][k]) > m) m = abs(t->v[i][k]);
        if (m > peak) peak = m;
        if (m < weakest) weakest = m;
    }
    if (peak * MT_PER_LSB < PS_MIN_PEAK_MT) { rec_fail("no magnet seen: is it fitted in the fork plate?"); goto out; }
    s_origin = 0;
    s_ref = true;
    s_have_tab = true;
    nvs_put(true, true);

    // Check run back to where the carriage was: how far measured and counted position differ on the way.
    s_maxdiff = 0;
    s_rec = 3;
    bool back = motor_sweep(start < 0 ? 0 : start > travel ? travel : start, c->speed_rpm);
    vTaskDelay(pdMS_TO_TICKS(3 * c->ps_poll_ms + 50));
    int n = snprintf(s_msg, sizeof(s_msg), "field %.0f to %.0f mT%s", weakest * MT_PER_LSB, peak * MT_PER_LSB,
                     peak > 31000 ? " (SENSOR RANGE EXCEEDED: magnet too strong or too close)" : "");
    if (back && n < (int)sizeof(s_msg)) snprintf(s_msg + n, sizeof(s_msg) - n, ", check run: largest difference %.2f turns", (float)s_maxdiff / motor_steps_per_rev());
    ESP_LOGI(TAG, "table recorded, %s", s_msg);
    s_rec = 4;
out:
    free(s_sum);
    free(s_cnt);
    s_sum = NULL;
    s_cnt = NULL;
    vTaskDelete(NULL);
}

esp_err_t possensor_record(void)
{
    const settings_t *c = settings_get();
    if (rec_busy()) return ESP_ERR_INVALID_STATE;
    s_msg[0] = 0;
    motor_status_t st;
    motor_get_status(&st);
    if (!PS_MODE(c)) { rec_fail("the sensor is switched off"); return ESP_OK; }
    for (int n = 0; n < PS_SENSORS; n++) if (!s_present[n]) { rec_fail("not all four sensors answer"); return ESP_OK; }
    if (!st.calibrated || st.uncertain) { rec_fail("set the closed and open limits first"); return ESP_OK; }
    if (st.cal_state >= 1 && st.cal_state <= 3) return ESP_ERR_INVALID_STATE;
    s_rec = 1;
    if (xTaskCreate(rec_task, "psrec", 4096, NULL, 4, NULL) != pdPASS) { s_rec = 0; return ESP_ERR_NO_MEM; }
    return ESP_OK;
}

esp_err_t possensor_clear(void)
{
    if (rec_busy()) return ESP_ERR_INVALID_STATE;
    s_have_tab = false;
    s_ref = false;
    s_valid = false;
    nvs_put(true, true);
    s_rec = 0;
    s_msg[0] = 0;
    return ESP_OK;
}

void possensor_get(ps_status_t *st)
{
    memset(st, 0, sizeof(*st));
    st->mode = PS_MODE(settings_get());
    st->bus = s_bus_ok;
    for (int n = 0; n < PS_SENSORS; n++) {
        st->present[n] = s_present[n];
        for (int a = 0; a < 3; a++) st->mt[n][a] = s_raw[n][a] * MT_PER_LSB;
    }
    st->table = s_have_tab;
    st->referenced = s_ref;
    st->valid = s_valid && fresh();
    st->fit_mt = s_fit;
    st->pos = s_pos;
    st->diff = s_diff;
    st->rec = s_rec;
    st->msg = s_msg;
    st->stops = s_stops;
    st->fixes = s_fixes;
    st->errors = s_errors;
}

void possensor_init(void)
{
    nvs_load();
    xTaskCreate(ps_task, "possensor", 4096, NULL, 3, NULL);
}
