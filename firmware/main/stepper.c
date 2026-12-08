#include <math.h>
#include "stepper.h"
#include "board.h"
#include "driver/gptimer.h"
#include "soc/gpio_reg.h"
#include "esp_log.h"

// Speeds are Q24.8 fixed point steps/s; acceleration is integer steps/s^2.
// Floats are not usable inside Xtensa ISRs, so the ramp uses dv = a / v per step.

#define STEP_HI() REG_WRITE(GPIO_OUT_W1TS_REG, BIT(PIN_STEP))
#define STEP_LO() REG_WRITE(GPIO_OUT_W1TC_REG, BIT(PIN_STEP))

static const char *TAG = "stepper";
static gptimer_handle_t s_timer;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_notify;

static volatile int32_t s_pos, s_target;
static volatile int8_t s_dir = 1;
static volatile bool s_running, s_halt;
static volatile uint32_t s_steps;
static uint32_t s_v, s_vmin, s_vmax, s_accel;

static inline void IRAM_ATTR set_dir(int8_t d)
{
    s_dir = d;
    if (d > 0) REG_WRITE(GPIO_OUT_W1TS_REG, BIT(PIN_DIR));
    else       REG_WRITE(GPIO_OUT_W1TC_REG, BIT(PIN_DIR));
}

static void IRAM_ATTR finish(BaseType_t *hpw)
{
    s_running = false;
    s_halt = false;
    s_target = s_pos;
    gptimer_set_alarm_action(s_timer, NULL);
    if (s_notify) vTaskNotifyGiveFromISR(s_notify, hpw);
}

static inline uint32_t IRAM_ATTR slower(uint32_t v, uint32_t dv, uint32_t floor)
{
    return (v > floor + dv) ? v - dv : floor;
}

static bool IRAM_ATTR on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ed, void *arg)
{
    BaseType_t hpw = pdFALSE;
    portENTER_CRITICAL_ISR(&s_mux);
    if (!s_running) {
        portEXIT_CRITICAL_ISR(&s_mux);
        return false;
    }
    if (s_halt) {
        finish(&hpw);
        portEXIT_CRITICAL_ISR(&s_mux);
        return hpw == pdTRUE;
    }

    STEP_HI();
    s_pos += s_dir;
    s_steps++;

    int32_t rem = (s_target - s_pos) * s_dir;  // >0: target still ahead
    uint32_t v = s_v >> 8;
    uint32_t stop_dist = (v * v) / (2 * s_accel);
    uint32_t dv = (s_accel << 16) / s_v;
    bool done = false;

    if (rem <= 0) {
        if (rem == 0 && s_v <= (s_vmin << 2)) {
            done = true;
        } else if (s_v <= s_vmin) {
            set_dir(-s_dir);  // overshot or retargeted behind us: reverse at crawl speed
        } else {
            s_v = slower(s_v, dv, s_vmin);
        }
    } else if ((uint32_t)rem <= stop_dist) {
        s_v = slower(s_v, dv, s_vmin);
    } else if (s_v > s_vmax) {
        s_v = slower(s_v, dv, s_vmax);
    } else if (s_v < s_vmax) {
        s_v += dv;
        if (s_v > s_vmax) s_v = s_vmax;
    }

    if (done) {
        STEP_LO();
        finish(&hpw);
    } else {
        gptimer_alarm_config_t ac = {
            .alarm_count = ed->alarm_value + 256000000u / s_v,
        };
        gptimer_set_alarm_action(timer, &ac);
        STEP_LO();
    }
    portEXIT_CRITICAL_ISR(&s_mux);
    return hpw == pdTRUE;
}

void stepper_init(TaskHandle_t notify_on_stop)
{
    s_notify = notify_on_stop;
    gpio_config_t io = {
        .pin_bit_mask = BIT64(PIN_STEP) | BIT64(PIN_DIR),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    STEP_LO();
    set_dir(1);

    gptimer_config_t tc = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,  // 1 us ticks
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tc, &s_timer));
    gptimer_event_callbacks_t cbs = { .on_alarm = on_alarm };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(s_timer));
    ESP_ERROR_CHECK(gptimer_start(s_timer));
    stepper_set_profile(1000, 2000);
}

void stepper_set_profile(float max_sps, float accel)
{
    if (accel > STEPPER_MAX_ACCEL) accel = STEPPER_MAX_ACCEL;
    if (accel < 50) accel = 50;
    if (max_sps > STEPPER_MAX_SPS) max_sps = STEPPER_MAX_SPS;
    if (max_sps < 20) max_sps = 20;
    float vmin = sqrtf(accel);  // speed reachable from standstill in one step
    if (vmin < 20) vmin = 20;
    if (vmin > max_sps) vmin = max_sps;

    portENTER_CRITICAL(&s_mux);
    s_vmax = (uint32_t)(max_sps * 256);
    s_vmin = (uint32_t)(vmin * 256);
    s_accel = (uint32_t)accel;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "profile: vmax=%.0f sps, accel=%.0f sps2, vstart=%.0f sps", max_sps, accel, vmin);
}

void stepper_move_to(int32_t target)
{
    portENTER_CRITICAL(&s_mux);
    s_target = target;
    if (!s_running && target != s_pos) {
        s_halt = false;
        s_steps = 0;
        s_v = s_vmin;
        set_dir(target > s_pos ? 1 : -1);
        s_running = true;
        uint64_t now = 0;
        gptimer_get_raw_count(s_timer, &now);
        gptimer_alarm_config_t ac = { .alarm_count = now + 50 };  // DIR setup time
        gptimer_set_alarm_action(s_timer, &ac);
    }
    portEXIT_CRITICAL(&s_mux);
}

void stepper_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    if (s_running) {
        uint32_t v = s_v >> 8;
        int32_t dist = (int32_t)((v * v) / (2 * s_accel)) + 1;
        s_target = s_pos + s_dir * dist;
    }
    portEXIT_CRITICAL(&s_mux);
}

void IRAM_ATTR stepper_halt(void) { s_halt = true; }

bool stepper_running(void) { return s_running; }
int32_t stepper_position(void) { return s_pos; }
int32_t stepper_target(void) { return s_target; }
uint32_t stepper_steps_since_start(void) { return s_steps; }

void stepper_set_position(int32_t pos)
{
    portENTER_CRITICAL(&s_mux);
    if (!s_running) {
        s_pos = pos;
        s_target = pos;
    }
    portEXIT_CRITICAL(&s_mux);
}
