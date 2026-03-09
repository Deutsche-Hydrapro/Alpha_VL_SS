// sensors.h - sensor reading interface
// D.perryman
// parkbrake 5.1
// rev: 1.0.1
// history:
// 1.0.1 - initial stub: ADC + RPM placeholders

#pragma once

#include "control_types.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void sensors_init(void);

// Called from control task (for now) every tick to fill SensorSnapshot.
// Later we can move to a dedicated monitoring task on core 0.
void sensors_poll(SensorSnapshot *out, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

