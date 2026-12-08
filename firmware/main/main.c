// Jalousie (window blind) controller - ESP-IDF firmware, basic version:
// open, close, stop and reverse direction over Matter (Wi-Fi), plus the two buttons on the board.
// ESP32-S3-WROOM-1 + TMC2209 + NEMA11 stepper, no end switches.
#include "buttons.h"
#include "io.h"
#include "motor.h"
#include "possensor.h"
#include "matter_ctl.h"
#include "settings.h"


void app_main(void)
{
    settings_init();
    io_init();
    motor_init();
    possensor_init();
    buttons_init();
    motor_set_state_cb(matter_publish_state);
    matter_start();
    io_beep(2, settings_get()->beep_ms);
    motor_boot_home();
}
