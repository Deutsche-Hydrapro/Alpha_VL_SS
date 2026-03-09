/*
 * Dale Perryman
 * Parkbrake 5.1
 * health.c rev 1.0.1
 *
 * 1.0.1 - Initial health model:
 *         - Populate a medium subset of HealthStatus
 *         - Purely combinational checks (no time-based latching yet)
 *         - No direct mode changes here; FSM still owns behaviour
 */

#include "health.h"
#include <string.h>     // memset
#include "esp_log.h"

static const char *TAG = "health";

// --- Thresholds (rough, to be tuned with real data) ---

// Pressure sanity (psi)
#define PRESSURE_MAX_PSI        2500.0f   // anything above → sensor suspect
#define PRESSURE_MIN_PSI        -10.0f    // anything below → sensor suspect

// Current limits (A)
#define MOTOR_OVERCURRENT_A     45.0f     // rough protection threshold

// Voltage limits (V) - using motor_voltage as a proxy for bus for now
#define SUPPLY_UNDERVOLT_V      9.0f      // below this → brownout risk

void health_update(HealthStatus          *h,
                   const SensorSnapshot  *s,
                   const RawInputs       *in,
                   const SystemState     *st,
                   uint32_t               now_ms)
{
    (void)st;
    (void)now_ms;

    // For rev 1.0.1, we do a simple "stateless" health snapshot each tick.
    // Later revisions can keep counters/timers inside HealthStatus instead
    // of zeroing the whole struct here.
    memset(h, 0, sizeof(*h));

    // -------- FLUID --------
    h->fluid.low_fluid = in->fluid_low;

    // -------- PRESSURE / SENSOR SANITY --------
    bool pressure_bad = (s->pressure < PRESSURE_MIN_PSI) ||
                        (s->pressure > PRESSURE_MAX_PSI);

    if (pressure_bad) {
        h->sensors.pressure_sensor_fault = true;
    }

    // -------- CURRENT / MOTOR --------
    h->motor.instant_a = s->motor_current;

    if (s->motor_current > MOTOR_OVERCURRENT_A) {
        h->motor.overcurrent = true;
        // In a later rev, we’ll grow overcurrent_ms here instead of
        // clearing HealthStatus every call.
    }

    // -------- SUPPLY / VOLTAGE --------
    h->supply.v_bus = s->motor_voltage; // proxy; later replace with real bus sense

    if (s->motor_voltage > 0.01f && s->motor_voltage < SUPPLY_UNDERVOLT_V) {
        h->supply.undervolt = true;
    }

    // -------- SENSOR AGGREGATE --------
    if (h->sensors.pressure_sensor_fault) {
        h->sensors.any_sensor_fault = true;
    }

    // -------- SUMMARY FLAGS (USED NOW / FUTURE FSM INPUT) --------
    // For now:
    //  - safe_to_clamp   = supply OK && not low fluid
    //  - safe_to_release = supply OK (even with low fluid, releasing is always "safer")
    //  - safe_to_move    = same as safe_to_release
    //  - degraded        = any sensor faults or undervolt/overcurrent
    bool any_hard_fault =
        h->sensors.any_sensor_fault ||
        h->supply.undervolt ||
        h->motor.overcurrent;

    h->summary.safe_to_clamp   = !h->fluid.low_fluid && !h->supply.undervolt;
    h->summary.safe_to_release = !h->supply.undervolt;
    h->summary.safe_to_move    = h->summary.safe_to_release;
    h->summary.degraded        = any_hard_fault;

    // Light debug (optional; comment out if chatty)
    // ESP_LOGD(TAG,
    //          "health: fluid_low=%d overI=%d underv=%d sens_bad=%d",
    //          h->fluid.low_fluid,
    //          h->motor.overcurrent,
    //          h->supply.undervolt,
    //          h->sensors.any_sensor_fault);
}
