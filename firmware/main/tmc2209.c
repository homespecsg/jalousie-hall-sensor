#include <math.h>
#include "tmc2209.h"
#include "board.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define REG_GCONF      0x00
#define REG_IFCNT      0x02
#define REG_IOIN       0x06
#define REG_IHOLD_IRUN 0x10
#define REG_TPOWERDOWN 0x11
#define REG_TPWMTHRS   0x13
#define REG_TCOOLTHRS  0x14
#define REG_SGTHRS     0x40
#define REG_SG_RESULT  0x41
#define REG_CHOPCONF   0x6C

static const char *TAG = "tmc2209";

static uint8_t crc8(const uint8_t *d, int len)
{
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        uint8_t b = d[i];
        for (int j = 0; j < 8; j++) {
            crc = ((crc >> 7) ^ (b & 1)) ? (crc << 1) ^ 0x07 : crc << 1;
            b >>= 1;
        }
    }
    return crc;
}

// PDN_UART is a single wire: TX goes through R2 (1k) and RX sits on the bus,
// so every byte we send is echoed back and must be read and discarded.
static void tmc_write(uint8_t reg, uint32_t val)
{
    uint8_t d[8] = { 0x05, TMC_SLAVE_ADDR, reg | 0x80, val >> 24, val >> 16, val >> 8, val, 0 };
    d[7] = crc8(d, 7);
    uart_flush_input(TMC_UART_NUM);
    uart_write_bytes(TMC_UART_NUM, d, sizeof(d));
    uart_wait_tx_done(TMC_UART_NUM, pdMS_TO_TICKS(20));
    uint8_t echo[8];
    uart_read_bytes(TMC_UART_NUM, echo, sizeof(echo), pdMS_TO_TICKS(5));
    vTaskDelay(pdMS_TO_TICKS(2));
}

static esp_err_t tmc_read(uint8_t reg, uint32_t *val)
{
    uint8_t req[4] = { 0x05, TMC_SLAVE_ADDR, reg, 0 };
    req[3] = crc8(req, 3);
    uart_flush_input(TMC_UART_NUM);
    uart_write_bytes(TMC_UART_NUM, req, sizeof(req));
    uint8_t buf[12];
    int n = uart_read_bytes(TMC_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(30));
    if (n < 8) return ESP_ERR_TIMEOUT;
    const uint8_t *r = buf + (n - 8);  // skip echo, if present
    if (r[0] != 0x05 || r[1] != 0xFF || r[2] != reg || crc8(r, 7) != r[7]) return ESP_ERR_INVALID_CRC;
    *val = (uint32_t)r[3] << 24 | (uint32_t)r[4] << 16 | (uint32_t)r[5] << 8 | r[6];
    return ESP_OK;
}

void tmc_init(void)
{
    gpio_config_t out = {
        .pin_bit_mask = BIT64(PIN_ENN) | BIT64(PIN_SPREAD) | BIT64(PIN_TMC_CLK) |
                        BIT64(PIN_ADD0) | BIT64(PIN_ADD1),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(PIN_ENN, 1);  // disabled until configured
    gpio_set_level(PIN_SPREAD, 0);
    gpio_set_level(PIN_TMC_CLK, 0);
    gpio_set_level(PIN_ADD0, TMC_SLAVE_ADDR & 1);
    gpio_set_level(PIN_ADD1, (TMC_SLAVE_ADDR >> 1) & 1);

    uart_config_t uc = {
        .baud_rate = TMC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(TMC_UART_NUM, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(TMC_UART_NUM, &uc));
    ESP_ERROR_CHECK(uart_set_pin(TMC_UART_NUM, PIN_UART_TX, PIN_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    vTaskDelay(pdMS_TO_TICKS(10));

    uint32_t ioin;
    if (tmc_read(REG_IOIN, &ioin) == ESP_OK) {
        ESP_LOGI(TAG, "TMC2209 found, version 0x%02lx", (unsigned long)(ioin >> 24));
    } else {
        ESP_LOGE(TAG, "TMC2209 not responding on UART (check motor supply / PDN_UART)");
    }
}

// Irms = (CS+1)/32 * Vfs/(Rsense+20mOhm) / sqrt(2)
static void current_bits(uint16_t ma, uint8_t *cs, bool *vsense)
{
    float k = 32.0f * 1.41421356f * (TMC_RSENSE_OHM + 0.02f) * (ma / 1000.0f);
    int c = (int)lroundf(k / 0.325f) - 1;
    *vsense = false;
    if (c < 16) {  // low current: use the high-sensitivity range for finer steps
        c = (int)lroundf(k / 0.180f) - 1;
        *vsense = true;
    }
    if (c < 0) c = 0;
    if (c > 31) c = 31;
    *cs = c;
}

esp_err_t tmc_apply(const tmc_config_t *cfg)
{
    uint8_t mres = 8;
    for (uint16_t m = cfg->microsteps; m > 1 && mres > 0; m >>= 1) mres--;

    uint8_t irun;
    bool vsense;
    current_bits(cfg->run_ma, &irun, &vsense);
    uint8_t ihold = (uint32_t)irun * cfg->hold_pct / 100;

    // pdn_disable + mstep_reg_select + multistep_filt; I_scale_analog = 0 since VREF is not connected
    uint32_t gconf = BIT(6) | BIT(7) | BIT(8);
    if (!cfg->stealthchop) gconf |= BIT(2);
    if (cfg->invert_dir)   gconf |= BIT(3);
    uint32_t chop = 0x10000053 | ((uint32_t)mres << 24) | (vsense ? BIT(17) : 0);

    uint32_t before = 0, after = 0;
    esp_err_t err = tmc_read(REG_IFCNT, &before);

    tmc_write(REG_GCONF, gconf);
    tmc_write(REG_CHOPCONF, chop);
    tmc_write(REG_IHOLD_IRUN, ihold | (uint32_t)irun << 8 | 6u << 16);
    tmc_write(REG_TPOWERDOWN, 20);
    tmc_write(REG_TPWMTHRS, 0);  // StealthChop at every speed
    tmc_write(REG_TCOOLTHRS, cfg->stall_detect ? 0xFFFFF : 0);
    tmc_write(REG_SGTHRS, cfg->stall_thrs);
    const uint32_t writes = 7;

    if (err == ESP_OK) err = tmc_read(REG_IFCNT, &after);
    if (err == ESP_OK && ((after - before) & 0xFF) != writes) err = ESP_FAIL;

    ESP_LOGI(TAG, "%u mA (CS=%u vsense=%d), hold %u%%, 1/%u steps, %s%s -> %s",
             cfg->run_ma, irun, vsense, cfg->hold_pct, cfg->microsteps,
             cfg->stealthchop ? "StealthChop" : "SpreadCycle", cfg->invert_dir ? ", inverted" : "",
             err == ESP_OK ? "ok" : esp_err_to_name(err));
    return err;
}

int tmc_sg_result(void)
{
    uint32_t v;
    return tmc_read(REG_SG_RESULT, &v) == ESP_OK ? (int)(v & 0x3FF) : -1;
}

void tmc_enable(bool on) { gpio_set_level(PIN_ENN, on ? 0 : 1); }
