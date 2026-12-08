#pragma once
// CONTROL1 (up) / CONTROL2 (down):
//   tap          -> run to fully open / closed
//   hold         -> move while held, stop on release
//   tap while moving -> stop
//   hold both 5 s    -> forget Wi-Fi and reboot into the setup access point
void buttons_init(void);
