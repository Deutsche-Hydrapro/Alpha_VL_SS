/*
 Dale Perryman
 Parkbrake 5.1
 health.h rev 1.0.1
 
 Centralised health evaluation:
  - consumes sensors + raw inputs + system state
  - produces a structured HealthStatus snapshot
 
 Parkbrake 5.1: only populated a medium subset of the full model,
 with room for expansion in future projects.
 */

#pragma once

#include <stdint.h>
#include "control_types.h"  // for HealthStatus, SensorSnapshot, RawInputs, SystemState

#ifdef __cplusplus
extern "C" {
#endif

void health_update(HealthStatus          *h,
                   const SensorSnapshot  *s,
                   const RawInputs       *in,
                   const SystemState     *st,
                   uint32_t               now_ms);

#ifdef __cplusplus
}
#endif
