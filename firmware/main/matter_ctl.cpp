// Matter Window Covering device (lift, position-aware) driving the motor.
// Matter lift percent100ths: 0 = fully open, 10000 = fully closed. The motor
// API uses the opposite scale (100 % = open), so values are mirrored here.
#include "matter_ctl.h"
extern "C" {
#include "io.h"
#include "motor.h"
#include "possensor.h"
#include "settings.h"
}

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_log.h>
#include <esp_matter.h>
#include <app-common/zap-generated/attributes/Accessors.h>
#include <app/clusters/window-covering-server/window-covering-server.h>
#include <app/server/Server.h>

static const char *TAG = "matter";

using namespace esp_matter;
using namespace esp_matter::endpoint;
using namespace chip::app::Clusters;

static uint16_t s_ep_id;
// Target value this firmware last wrote itself. Writing the attribute calls app_attribute_update_cb like a command
// from a controller does; without this check the status report re-commanded the motor (2026-11-26: a tight close
// was cut short by its own report).
static volatile uint16_t s_pub_tgt = 0xFFFF;
static volatile bool s_calibrating;

static uint16_t pct_to_matter(float pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return (uint16_t)((100.0f - pct) * 100.0f + 0.5f);
}

namespace {
class MotorDelegate : public WindowCovering::Delegate {
public:
    CHIP_ERROR HandleMovement(WindowCovering::WindowCoveringType type) override
    {
        if (type != WindowCovering::WindowCoveringType::Lift) return CHIP_NO_ERROR;
        chip::app::DataModel::Nullable<chip::Percent100ths> target;
        if (WindowCovering::Attributes::TargetPositionLiftPercent100ths::Get(mEndpoint, target) !=
                chip::Protocols::InteractionModel::Status::Success ||
            target.IsNull()) {
            return CHIP_ERROR_READ_FAILED;
        }
        float pct = 100.0f - target.Value() / 100.0f;
        ESP_LOGI(TAG, "move to %.1f %%", pct);
        motor_goto_pct(pct);
        return CHIP_NO_ERROR;
    }

    CHIP_ERROR HandleStopMotion() override
    {
        motor_stop();
        return CHIP_NO_ERROR;
    }
};

MotorDelegate s_delegate;
}  // namespace

static void app_event_cb(const chip::DeviceLayer::ChipDeviceEvent *event, intptr_t arg)
{
    switch (event->Type) {
    case chip::DeviceLayer::DeviceEventType::kCommissioningComplete:
        ESP_LOGI(TAG, "commissioning complete");
        io_status_led(LED_OFF);
        io_beep_force(2, settings_get()->beep_ms);
        break;
    case chip::DeviceLayer::DeviceEventType::kFabricRemoved:
        if (chip::Server::GetInstance().GetFabricTable().FabricCount() == 0) {
            ESP_LOGW(TAG, "last fabric removed, reopening commissioning window");
            io_status_led(LED_BLINK_FAST);
            auto &mgr = chip::Server::GetInstance().GetCommissioningWindowManager();
            if (!mgr.IsCommissioningWindowOpen()) {
                mgr.OpenBasicCommissioningWindow(chip::System::Clock::Seconds16(settings_get()->commission_window_s),
                                                 chip::CommissioningWindowAdvertisement::kDnssdOnly);
            }
        }
        break;
    default:
        break;
    }
}

// Window Covering "Mode" attribute: bit 0 = motor direction reversed, bit 1 = calibration mode.
#define MODE_REVERSED    0x01
#define MODE_CALIBRATION 0x02

// Calibration mode switched on: find both ends (stall search), then leave calibration mode again.
static void calibrate_task(void *)
{
    motor_status_t st;
    if (motor_cal_auto() == ESP_OK) {
        do {
            vTaskDelay(pdMS_TO_TICKS(500));
            motor_get_status(&st);
        } while (st.cal_state >= 1 && st.cal_state <= 3);
        ESP_LOGI(TAG, "limit search %s: %s", st.cal_state == 4 ? "done" : "failed", st.cal_msg ? st.cal_msg : "");
#if CONFIG_JAL_POSITION_SENSOR
        if (st.cal_state == 4) possensor_record();
#endif
    } else {
        ESP_LOGW(TAG, "limit search could not start");
    }
    esp_matter_attr_val_t mode = esp_matter_bitmap8(settings_get()->invert_dir ? MODE_REVERSED : 0);
    attribute::update(s_ep_id, WindowCovering::Id, WindowCovering::Attributes::Mode::Id, &mode);
    s_calibrating = false;
    vTaskDelete(NULL);
}

static void mode_written(uint8_t mode)
{
    settings_t *c = settings_get();
    bool rev = mode & MODE_REVERSED;
    if (rev != c->invert_dir) {
        motor_stop();
        c->invert_dir = rev;
        settings_save();
        motor_apply_settings();
        ESP_LOGI(TAG, "motor direction %s", rev ? "reversed" : "normal");
    }
    if ((mode & MODE_CALIBRATION) && !s_calibrating) {
        s_calibrating = true;
        if (xTaskCreate(calibrate_task, "calibrate", 4096, NULL, 4, NULL) != pdPASS) s_calibrating = false;
    }
}

static esp_err_t app_attribute_update_cb(attribute::callback_type_t type, uint16_t endpoint_id, uint32_t cluster_id,
                                         uint32_t attribute_id, esp_matter_attr_val_t *val, void *)
{
    if (type == attribute::POST_UPDATE && endpoint_id == s_ep_id && cluster_id == WindowCovering::Id &&
        attribute_id == WindowCovering::Attributes::Mode::Id) {
        mode_written(val->val.u8);
        return ESP_OK;
    }
    // The window covering delegate is not reliably invoked, so motion is driven from the target attribute.
    if (type != attribute::POST_UPDATE || endpoint_id != s_ep_id || cluster_id != WindowCovering::Id ||
        attribute_id != WindowCovering::Attributes::TargetPositionLiftPercent100ths::Id) {
        return ESP_OK;
    }
    if (val->type != ESP_MATTER_VAL_TYPE_NULLABLE_UINT16 || val->val.u16 == 0xFFFF) return ESP_OK;
    if (val->val.u16 == s_pub_tgt) return ESP_OK;  // our own status report, not a command
    float pct = 100.0f - val->val.u16 / 100.0f;
    ESP_LOGI(TAG, "target attribute -> move to %.1f %%", pct);
    motor_goto_pct(pct);
    return ESP_OK;
}

static esp_err_t app_identification_cb(identification::callback_type_t, uint16_t, uint8_t, uint8_t, void *)
{
    return ESP_OK;
}

extern "C" void matter_start(void)
{
    node::config_t node_config;
    node_t *node = node::create(&node_config, app_attribute_update_cb, app_identification_cb);
    if (!node) {
        ESP_LOGE(TAG, "failed to create node");
        return;
    }

    motor_status_t st;
    motor_get_status(&st);

    window_covering::config_t wc_config;
    wc_config.window_covering.delegate = &s_delegate;
    wc_config.window_covering.mode = settings_get()->invert_dir ? MODE_REVERSED : 0;  // direction is kept in our own settings
    wc_config.window_covering.feature_flags = cluster::window_covering::feature::lift::get_id();
    endpoint_t *ep = window_covering::create(node, &wc_config, ENDPOINT_FLAG_NONE, nullptr);
    if (!ep) {
        ESP_LOGE(TAG, "failed to create window covering endpoint");
        return;
    }
    cluster_t *cl = cluster::get(ep, WindowCovering::Id);
    cluster::window_covering::feature::position_aware_lift::config_t pal;
    pal.current_position_lift_percent_100ths = nullable<uint16_t>(pct_to_matter(motor_pct(st.pos)));
    pal.target_position_lift_percent_100ths = nullable<uint16_t>(pct_to_matter(motor_pct(st.target)));
    cluster::window_covering::feature::position_aware_lift::add(cl, &pal);
    s_ep_id = endpoint::get_id(ep);

    esp_err_t err = esp_matter::start(app_event_cb);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_matter start failed: %d", err);
        return;
    }
    if (!matter_commissioned()) io_status_led(LED_BLINK_FAST);  // waiting to be paired
}

extern "C" bool matter_commissioned(void)
{
    return chip::Server::GetInstance().GetFabricTable().FabricCount() > 0;
}

extern "C" void matter_factory_reset(void)
{
    esp_matter::factory_reset();
}

extern "C" void matter_publish_state(void)
{
    if (!s_ep_id) return;
    motor_status_t st;
    motor_get_status(&st);

    esp_matter_attr_val_t cur = esp_matter_nullable_uint16(nullable<uint16_t>(pct_to_matter(motor_pct(st.pos))));
    esp_matter_attr_val_t tgt = esp_matter_nullable_uint16(nullable<uint16_t>(pct_to_matter(motor_pct(st.target))));
    // OperationalStatus: bits 0-1 global, 2-3 lift. 1 = opening, 2 = closing.
    uint8_t dir = !st.moving ? 0 : (st.target > st.pos ? 1 : 2);
    esp_matter_attr_val_t op = esp_matter_bitmap8((uint8_t)(dir | (dir << 2)));

    s_pub_tgt = pct_to_matter(motor_pct(st.target));
    attribute::update(s_ep_id, WindowCovering::Id, WindowCovering::Attributes::CurrentPositionLiftPercent100ths::Id, &cur);
    attribute::update(s_ep_id, WindowCovering::Id, WindowCovering::Attributes::TargetPositionLiftPercent100ths::Id, &tgt);
    attribute::update(s_ep_id, WindowCovering::Id, WindowCovering::Attributes::OperationalStatus::Id, &op);
}
