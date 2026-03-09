#pragma once
//rev 1.0.1
#include "control_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Call once at startup from app_main
void inputs_init(void);

// Poll GPIOs, update current inputs and return event bits based on edges
EventFlags inputs_poll(RawInputs *out_inputs, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
