#include "buttons.h"
#include "board.h"
#include "io.h"
#include "matter_ctl.h"
#include "motor.h"
#include "settings.h"
#include "stepper.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#define POLL_MS        10

typedef struct {
    gpio_num_t pin;
    bool pressed;
    uint8_t cnt;
    bool consumed;  // this press stopped the motor, so its release does nothing
    int64_t t_press;
} button_t;

static const char *TAG = "buttons";

static void buttons_task(void *arg)
{
    button_t btn[2] = { { .pin = PIN_BTN_UP }, { .pin = PIN_BTN_DOWN } };
    bool both = false, reset_done = false;
    int64_t t_both = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        int64_t now = esp_timer_get_time() / 1000;

        for (int i = 0; i < 2; i++) {
            button_t *b = &btn[i];
            bool raw = gpio_get_level(b->pin) == 0;
            if (raw == b->pressed) {
                b->cnt = 0;
                continue;
            }
            if (++b->cnt < settings_get()->button_debounce_ms / POLL_MS) continue;
            b->cnt = 0;
            b->pressed = raw;

            if (raw) {
                if (btn[0].pressed && btn[1].pressed) {
                    motor_stop();
                    both = true;
                    t_both = now;
                    btn[0].consumed = btn[1].consumed = true;
                } else if (stepper_running()) {
                    // any button stops a move; only while the closed stop is searched, DOWN means "the stop is here"
                    if ((i == 0) == settings_get()->invert_btn && motor_down_marks_stop()) motor_down();
                    else motor_stop();
                    b->consumed = true;
                } else {
                    b->consumed = false;
                    b->t_press = now;
                    if ((i == 0) != settings_get()->invert_btn) motor_up();
                    else motor_down();
                }
            } else {
                if (!b->consumed && now - b->t_press >= settings_get()->button_hold_ms) motor_stop();
                both = false;
            }
        }

        if (both && !reset_done && now - t_both >= settings_get()->button_reset_ms) {
            reset_done = true;
            ESP_LOGW(TAG, "both buttons held: Matter factory reset");
            io_beep_force(5, settings_get()->beep_ms);
            vTaskDelay(pdMS_TO_TICKS(1200));
            matter_factory_reset();
        }
    }
}

void buttons_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = BIT64(PIN_BTN_UP) | BIT64(PIN_BTN_DOWN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,  // board has 10k pull-ups too
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    xTaskCreate(buttons_task, "buttons", 4096, NULL, 6, NULL);
}
