//D.perryman
//Parkbrake 5.1
//rev 1.0.1
//a basic pure-logic module or a state machine skeleton
#pragma once
#include "control_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void mode_manager_init(SystemState *st, NormalMode last_norm_mode);

// One “tick” of the state machine.
// - now_ms: monotonic ms tick
void mode_manager_tick(SystemState          *st,
                       uint32_t              now_ms,
                       const RawInputs      *inputs,
                       const SensorSnapshot *sens,
                       const HealthStatus   *health,
                       EventFlags            events,
                       ActuatorCommand      *out_cmd,
                       CoreFlags            *core_flags);

#ifdef __cplusplus
}
#endif
