#pragma once
#include "control_types.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Simple status LED control (Phase 1)
void actuator_init(void);
void actuator_apply(const ActuatorCommand *cmd);

// New (Phase 2)
void actuator_led_set(bool on);

#ifdef __cplusplus
}
#endif

//rev 1.0.1