# Jalousie basic firmware

A cut-down version of the Jalousie window motor firmware (`../firmware-matter`) for the Jalousie controller board
(ESP32-S3-WROOM-1 + TMC2209 + NEMA11 stepper, no end switches). Made 2026-12-09.

**State: builds (default configuration and with the position sensor option on, 2026-12-09). Never flashed, never run on hardware.**

## What it does
- Matter over Wi-Fi, device type Window Covering (lift, position aware). Pairing over Bluetooth, which is switched
  off once the unit is paired.
- Open, close, stop and go to a percentage from any Matter controller.
- Swap direction: Window Covering attribute `Mode`, bit 0 (motor direction reversed). Stored on the unit.
- Find the end positions: `Mode` bit 1 (calibration mode) starts the automatic limit search (the motor runs into
  both ends until the driver reports a stall). The unit clears the bit when the search has ended.
- The two buttons on the board: up, down, any button stops a move, both held 5 s = Matter factory reset.
- Buzzer and the two LEDs as in the full firmware.

## What was taken out
Web pages and the settings page, firmware update over Wi-Fi, the BLE and ESP-NOW remote listeners, MQTT
settings, the network name setting. There is no way to change a setting on a running unit except direction and
calibration; every other value is the default in `main/settings.c`. Updates go over the USB-C socket.

## Different defaults from the full firmware
- Closed-end search after power-up: only when the power went off during a move (full firmware: at every power-up).
- Tight close (push into the closed stop at 1000 mA): off.

## Position sensor board (optional)
Not built by default. `idf.py menuconfig` -> "Jalousie basic firmware" -> "Support the position sensor board".
With it on, the sensor table is recorded after a successful limit search. Untested, like the sensor code itself.

## Build
    ./build.sh          # ESP-IDF v5.3 in ~/esp/esp-idf, esp-matter in ~/esp/esp-matter

## To be checked on hardware before use
- Whether the controller in use shows the `Mode` attribute at all. Apple Home and Home Assistant do not offer it in
  their normal screens; chip-tool can write it (`windowcovering write mode 1 <node> 1`).
- The automatic limit search depends on stall detection, which was not reliable on the first window it was tried
  on (dry screw, see the project notes). Without a successful search the travel is 10 motor turns from wherever
  the unit stood at first start.
- Storage: settings are kept under their own name ("jalbasic"), so a unit that ran the full firmware starts with
  defaults (travel and direction have to be set again); its Matter pairing is kept.
