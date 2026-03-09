//D.perryman
//parkbrake 5.1
//rev 1.0.1
//core definitions
//This gives us a single source of truth for all the logic types.

#pragma once
#include <stdint.h>
#include <stdbool.h>

//================= MODES =================

typedef enum {
    MODE_POST = 0,
    MODE_IDLE,
    MODE_LATCHED,
    MODE_ESTOP,
    MODE_PAUSE
} SystemMode;

typedef enum {
    SUBMODE_NONE = 0,

    // POST
    SUB_POST_BEGIN,
    SUB_POST_IDLE,
    SUB_POST_LATCH,

    // IDLE
    SUB_IDLE_EXECUTE,
    SUB_IDLE_HOLD,

    // LATCHED
    SUB_LATCH_EXECUTE,
    SUB_LATCH_HOLD,

    // ESTOP
    SUB_ESTOP_EXECUTE,
    SUB_ESTOP_HOLD,

    // PAUSE
    SUB_PAUSE_HALT,
    SUB_PAUSE_BLEED
} SystemSubmode;

// Last normal mode to return to from POST/ESTOP/PAUSE
typedef enum {
    NORM_IDLE = 0,
    NORM_LATCHED = 1
} NormalMode;

//================= RAW INPUTS =================

typedef struct {
    bool brake_on;        // from GPIO19
    bool brake_off;       // from GPIO18
    bool bleed_pause;     // from GPIO5

    bool main_supply_ok;  // from dropout detector (GPIO22)
    bool backup_supply_ok;

    bool fluid_low;       // from fluid sensor (GPIO27 HIGH = low fluid)
} RawInputs;

//================= SENSOR SNAPSHOT =================

typedef struct {
    float pressure;          // line pressure (psi) (2000psi @ 3V) ADC1_0
    float motor_current;     // A (0.3mΩ shunt on motor low side amplied via AIN180A3) ADC1_3
    float motor_voltage;     // V (Reading at motor terminal scaled-down via isolated HCNR linear-coupler circuit) ADC1_7
    float temp_manifold;     // °C (LMT87 -13.7mv/℃) ADC1_6

    // Digital inputs
    float temp_electronics;  // °C (Digital DHT11)
    float motor_rpm_A;       // pulse(12cpr)
    float motor_rpm_B;       // ditto (12cpr) 
} SensorSnapshot;

//================= HEALTH / FLAGS =================

 /* 
 Full automotive-style health model.
 Parkbrake 5.1 is only actively using a subset, but the rest is reserved for future projects that (longevity/ hydrid VVMC HPUs / generic HPU).
 */
typedef struct {

    // ---------------- FLUID ----------------
    struct {
        bool low_fluid;          // <- USED NOW (from fluid level switch)
        bool fluid_sensor_fault; // reserved (stuck high/low, impl later)
    } fluid;

    // ---------------- MOTOR / DRIVE ----------------
    struct {
        bool overcurrent;        // <- USED NOW (simple instantaneous check)
        bool stalled;            // reserved (commanded but no RPM)
        bool rpm_mismatch;       // reserved (map vs actual torque/speed)

        float instant_a;         // <- USED NOW (mirror of last sample)
        float avg_a;             // reserved (filtered current)

        uint32_t overcurrent_ms; // reserved (time above limit)
        uint32_t stalled_ms;     // reserved (time stalled)
    } motor;

    // ---------------- SUPPLY / POWER ----------------
    struct {
        bool undervolt;          // <- USED NOW (rough brownout check)
        bool overvolt;           // reserved
        bool brownout_imminent;  // reserved

        float v_bus;             // <- USED NOW (from motor_voltage proxy)
        float v_logic;           // reserved (3.3V rail)

        uint32_t undervolt_ms;   // reserved (time below threshold)
    } supply;

    // ---------------- SENSORS (ANALOG + DIGITAL) ----------------
    struct {
        bool pressure_sensor_fault; // <- USED NOW (out-of-range pressure)
        bool temp_sensor_fault;     // reserved
        bool encoder_fault;         // reserved
        bool any_sensor_fault;      // <- USED NOW (aggregate)
    } sensors;

    // ---------------- SUMMARY / SAFETY ENVELOPES ----------------
    struct {
        bool safe_to_move;      // <- USED NOW (for future use in FSM)
        bool safe_to_clamp;     // <- USED NOW
        bool safe_to_release;   // <- USED NOW
        bool degraded;          // <- USED NOW (true if running with faults)
    } summary;

} HealthStatus;

// Core flags (you can later mirror these to LEDs etc.)
typedef struct {
    bool estop_1;      // FLAG_ESTP_1
    bool err_fluid;    // FLAG_CON_ERR_fl
    bool err_2;
    bool err_3;
    bool err_4;
    bool err_5;
    bool err_6;
    bool err_7;
    bool err_8;
    bool err_9;
    bool err_10;
    bool err_11;
} CoreFlags;

//================= EVENTS =================

// Bitfield of events detected this tick
typedef uint32_t EventFlags;

enum {
    EV_NONE                 = 0,

    // Supply
    EV_MAIN_SUPPLY_DROPOUT  = 1u << 0,
    EV_MAIN_SUPPLY_RETURN   = 1u << 1,

    // Brake controls
    EV_BRAKE_ON             = 1u << 2,
    EV_BRAKE_OFF            = 1u << 3,

    // Pause / bleed
    EV_BLEED_PAUSE_IN       = 1u << 4,
    EV_BLEED_PAUSE_OUT      = 1u << 5,

    // POST
    EV_POST_DONE            = 1u << 6,
    EV_SAFETY_FAIL          = 1u << 7,

    // Motor monitoring
    EV_ACTIVE_MOTOR         = 1u << 8,
    EV_PASSIVE_MOTOR        = 1u << 9,

    // Fluid sensor
    EV_FLUID_LOW            = 1u << 10,
    EV_FLUID_OK             = 1u << 11,

    // Error / condition events (from monitor)
    EV_HIGH_TEMP            = 1u << 12,
    EV_HIGH_CURRENT         = 1u << 13,
    EV_HIGH_SPIKES          = 1u << 14,
    EV_LOW_SUPPLY           = 1u << 15,
    EV_DANGER_CURRENT       = 1u << 16,

    EV_SOFTWARE_INT_ERR     = 1u << 17,
    EV_SOFTWARE_CORE_ERR    = 1u << 18,
    EV_SOFTWARE_MONIT_ERR   = 1u << 19,
    EV_SOFTWARE_MEM_ERR     = 1u << 20,
    EV_SOFTWARE_CRASH       = 1u << 21
};

//================= ACTUATOR COMMAND =================

typedef enum {
    VALVE_OPEN = 0,
    VALVE_CLOSED
} ValveState;

typedef struct {
    bool motor_enable;      // true = motor powered
    float motor_target_pwm; // 0.0..1.0 for softstart/throttle

    ValveState valve_state; // NC valve open / closed
} ActuatorCommand;

//================= SYSTEM STATE =================

typedef struct {
    SystemMode    mode;
    SystemSubmode submode;
    NormalMode    last_norm_mode;

    uint32_t      state_entry_ms;   // timestamp (ms) when entering (mode,submode)
    bool          estop_latched;
    uint32_t latch_reached_target_ms;
    uint32_t estop_reached_target_ms; // pressure overshoot debounce
    uint32_t latch_maintain_start_ms;   // first time a top-up cycle starts
    bool     latch_maintain_active;     // are we currently in a top-up burst?

} SystemState;


