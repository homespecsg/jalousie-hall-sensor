// Matter Window Covering endpoint backed by the motor.
#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void matter_start(void);
bool matter_commissioned(void);
void matter_factory_reset(void);  // wipes pairing + Wi-Fi, reboots
void matter_publish_state(void);  // push position/motion to Matter

#ifdef __cplusplus
}
#endif
