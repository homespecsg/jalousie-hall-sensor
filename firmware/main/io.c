#include "io.h"
#include "board.h"
#include "settings.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

typedef struct { uint8_t count; uint16_t ms; } beep_t;

static QueueHandle_t s_beeps;
static volatile led_mode_t s_status = LED_OFF;

static void buzzer(bool on)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, on ? 512 : 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void io_task(void *arg)
{
    uint32_t tick = 0;
    beep_t b;
    for (;;) {
        if (xQueueReceive(s_beeps, &b, pdMS_TO_TICKS(50)) == pdTRUE) {
            for (int i = 0; i < b.count; i++) {
                buzzer(true);
                vTaskDelay(pdMS_TO_TICKS(b.ms));
                buzzer(false);
                if (i + 1 < b.count) vTaskDelay(pdMS_TO_TICKS(settings_get()->beep_gap_ms));
            }
        }
        tick++;
        int level;
        switch (s_status) {
        case LED_ON:         level = 1; break;
        case LED_BLINK_FAST: level = (tick / 4) & 1; break;   // ~2.5 Hz
        case LED_BLINK_SLOW: level = (tick / 20) & 1; break;  // ~0.5 Hz
        default:             level = 0; break;
        }
        gpio_set_level(PIN_LED_STATUS, level);
    }
}

void io_init(void)
{
    gpio_config_t leds = {
        .pin_bit_mask = BIT64(PIN_LED_STATUS) | BIT64(PIN_LED_MOTOR),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&leds));
    gpio_set_level(PIN_LED_STATUS, 0);
    gpio_set_level(PIN_LED_MOTOR, 0);

    // Square wave drive works for both passive and active buzzers
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = settings_get()->beep_hz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .gpio_num = PIN_BUZZER,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));

    s_beeps = xQueueCreate(4, sizeof(beep_t));
    xTaskCreate(io_task, "io", 2048, NULL, 3, NULL);
}

void io_status_led(led_mode_t mode) { s_status = mode; }
void io_motor_led(bool on) { gpio_set_level(PIN_LED_MOTOR, on); }

void io_beep_force(uint8_t count, uint16_t ms)
{
    beep_t b = { count, ms };
    xQueueSend(s_beeps, &b, 0);
}

void io_beep(uint8_t count, uint16_t ms)
{
    if (settings_get()->beep) io_beep_force(count, ms);
}
