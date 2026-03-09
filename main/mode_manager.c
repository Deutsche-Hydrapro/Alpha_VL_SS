/*
Dale Perryman
Parkbrake 5.1
rev 1.0.7

1.0.1 - initial skeleton with POST/IDLE/LATCH/ESTOP/PAUSE handlers
1.0.2 - boot directly into IDLE for testing (skip POST for now)
1.0.3 - Add temporary sensor thresholds + helpers for ActuatorCommand
1.0.4 - Integrate pressure-based behaviour into IDLE/LATCHED/ESTOP
1.0.5 - Refine ESTOP semantics + pause semantics
1.0.6 - Invert valve logic to match NC valve behaviour
1.0.7 - Add simple anti-bounce build-hold delays for LATCH & ESTOP
         (avoid on/off chattering around pressure target)
*/

#include "mode_manager.h"
#include <string.h> // memset
#include "actuator.h"


// ===================== Control thresholds =====================

// Target line pressure when latched (psi)
#define PRESSURE_TARGET_PSI        1800.0f

// Threshold below which we consider the line "released" (psi)
#define PRESSURE_RELEASE_PSI         10.0f
#define RELEASE_PULSE_MS             200u     // coil on time per pulse
#define IDLE_RELIEF_GUARD_MS         500u   // minimum time between relief pulses (prevents chatter)
#define IDLE_RELIEF_RETRIGGER_PSI    10.0f // if pressure rises above this in IDLE_HOLD, start relief

// How far pressure can drop before we re-pump in LATCH_HOLD (psi)
#define PRESSURE_RECHARGE_DELTA     200.0f

// PWM levels for different situations (0.0f–1.0f)
#define PWM_LATCH_BUILD              0.85f   // normal latch build
#define PWM_ESTOP_BUILD              0.90f   // hard slam for ESTOP
#define PWM_LATCH_MAINTAIN           0.95f   // top-up in LATCH_HOLD

// Extra timing for anti-bounce behaviour (ms)
#define LATCH_BUILD_OVERRUN_MS      300u     // keep building after first hit
#define ESTOP_BUILD_OVERRUN_MS      500u     // slightly longer for ESTOP
#define LATCH_MAINTAIN_MIN_MS      1000u    // min time to run a top-up burst

// Bleed timing (ms)
#define BLEED_PRIME_MS          10000

#define BLEED_SLOW_TOTAL_MS    20000
#define BLEED_SLOW_OPEN_MS      1000
#define BLEED_SLOW_CLOSED_MS    1500

#define BLEED_FAST_TOTAL_MS     5000
#define BLEED_FAST_OPEN_MS       100
#define BLEED_FAST_CLOSED_MS     500


// Helper to compute ms in current state:
static inline uint32_t ms_in_state(const SystemState *st, uint32_t now_ms) {
    return now_ms - st->state_entry_ms;
}

// Valve pulse helper:
static bool pulse_open(uint32_t t_ms, uint32_t open_ms, uint32_t closed_ms)
    {
        uint32_t period = open_ms + closed_ms;
        uint32_t phase  = t_ms % period;
        return (phase < open_ms);
    }

// Pressure helper
static inline bool pressure_at_or_above_target(const SensorSnapshot *sens) {
    return (sens->pressure >= PRESSURE_TARGET_PSI);
}

// ===================== Command helpers =====================

// NOTE: VALVE_OPEN / VALVE_CLOSED are logical states only.
// Actual electrical polarities are handled in actuator.c.

static void cmd_idle_release(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 0;
    cmd->motor_target_pwm = 0.0f;
    cmd->valve_state      = VALVE_OPEN;   // dump/release line
}

static void cmd_idle_hold(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 0;
    cmd->motor_target_pwm = 0.0f;
    cmd->valve_state      = VALVE_CLOSED;   // keep released
}

static void cmd_latch_build(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 1;
    cmd->motor_target_pwm = PWM_LATCH_BUILD;
    cmd->valve_state      = VALVE_CLOSED; // build pressure
}

static void cmd_latch_hold(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 0;
    cmd->motor_target_pwm = 0.0f;
    cmd->valve_state      = VALVE_CLOSED; // hold pressure
}

static void cmd_latch_maintain(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 1;
    cmd->motor_target_pwm = PWM_LATCH_MAINTAIN;
    cmd->valve_state      = VALVE_CLOSED; // gentle top-up
}

static void cmd_estop_build(ActuatorCommand *cmd)
{
    cmd->motor_enable     = 1;
    cmd->motor_target_pwm = PWM_ESTOP_BUILD;
    cmd->valve_state      = VALVE_CLOSED; // emergency clamp
}

//----------------- POST MODE -----------------

static void handle_post_mode(SystemState *st, uint32_t now_ms,
                             const RawInputs *in,
                             const SensorSnapshot *sens,
                             const HealthStatus *health,
                             EventFlags events,
                             ActuatorCommand *cmd,
                             CoreFlags *flags)
{
    (void)in; (void)sens; (void)health; (void)flags;

    uint32_t t_ms = ms_in_state(st, now_ms);

    switch (st->submode) {
    case SUB_POST_BEGIN:
        if (t_ms == 0) {
            if (st->last_norm_mode == NORM_IDLE) {
                st->submode = SUB_POST_IDLE;
            } else {
                st->submode = SUB_POST_LATCH;
            }
            st->state_entry_ms = now_ms;
        }
        break;

    case SUB_POST_IDLE:
        if (events & EV_MAIN_SUPPLY_DROPOUT) {
            st->mode           = MODE_ESTOP;
            st->submode        = SUB_ESTOP_EXECUTE;
            st->estop_latched  = true;
            st->state_entry_ms = now_ms;
            return;
        }
        if (events & EV_POST_DONE) {
            st->mode           = MODE_IDLE;
            st->submode        = SUB_IDLE_EXECUTE;
            st->state_entry_ms = now_ms;
            st->last_norm_mode = NORM_IDLE;
        }
        break;

    case SUB_POST_LATCH:
        if (events & EV_MAIN_SUPPLY_DROPOUT) {
            st->mode           = MODE_ESTOP;
            st->submode        = SUB_ESTOP_EXECUTE;
            st->estop_latched  = true;
            st->state_entry_ms = now_ms;
            return;
        }
        if (events & EV_POST_DONE) {
            st->mode           = MODE_LATCHED;
            st->submode        = SUB_LATCH_EXECUTE;
            st->state_entry_ms = now_ms;
            st->last_norm_mode = NORM_LATCHED;
        }
        break;

    default:
        st->submode        = SUB_POST_BEGIN;
        st->state_entry_ms = now_ms;
        break;
    }

    // POST → safe by default
    cmd_idle_release(cmd);
}


//================== IDLE ==================
static void handle_idle_mode(SystemState *st, uint32_t now_ms,
                             const RawInputs *in,
                             const SensorSnapshot *sens,
                             const HealthStatus *health,
                             EventFlags events,
                             ActuatorCommand *cmd,
                             CoreFlags *flags)
{
    (void)health;
    (void)flags;

    uint32_t t_ms = ms_in_state(st, now_ms);

    switch (st->submode) {

    case SUB_IDLE_EXECUTE:
        // One-time release pulse to dump any residual pressure.
        // Coil ON only for RELEASE_PULSE_MS, then we go to HOLD.
        if (t_ms < RELEASE_PULSE_MS) {
            cmd_idle_release(cmd);   // energise valve open
        } else {
            cmd_idle_hold(cmd);      // coil off
            st->submode        = SUB_IDLE_HOLD;
            st->state_entry_ms = now_ms;
        }

        // Mode transitions (same as you already had)
        if (events & EV_BRAKE_ON) {
            st->mode           = MODE_LATCHED;
            st->submode        = SUB_LATCH_EXECUTE;
            st->last_norm_mode = NORM_LATCHED;
            st->state_entry_ms = now_ms;
        } else if ((events & EV_BLEED_PAUSE_IN) && in->main_supply_ok) {
            st->mode           = MODE_PAUSE;
            st->submode        = SUB_PAUSE_HALT;
            st->state_entry_ms = now_ms;
        }
        break;

    case SUB_IDLE_HOLD: {
        // Default: coil off, valve closed. Monitor pressure creep.
        cmd_idle_hold(cmd);

        // If pressure creeps up, do a brief relief pulse, but rate-limit it.
        static uint32_t last_relief_ms = 0;

        if (sens->pressure >= IDLE_RELIEF_RETRIGGER_PSI &&
            (now_ms - last_relief_ms) >= IDLE_RELIEF_GUARD_MS) {

            // Pulse valve open for RELEASE_PULSE_MS by temporarily re-entering EXECUTE.
            last_relief_ms     = now_ms;
            st->submode        = SUB_IDLE_EXECUTE;
            st->state_entry_ms = now_ms;
        }

        // transitions
        if (events & EV_BRAKE_ON) {
            st->mode           = MODE_LATCHED;
            st->submode        = SUB_LATCH_EXECUTE;
            st->last_norm_mode = NORM_LATCHED;
            st->state_entry_ms = now_ms;
        } else if ((events & EV_BLEED_PAUSE_IN) && in->main_supply_ok) {
            st->mode           = MODE_PAUSE;
            st->submode        = SUB_PAUSE_HALT;
            st->state_entry_ms = now_ms;
        }
    } break;

    default:
        st->submode        = SUB_IDLE_EXECUTE;
        st->state_entry_ms = now_ms;
        cmd_idle_hold(cmd);
        break;
    }
      st->last_norm_mode = NORM_IDLE;
}



//================== LATCHED ==================

static void handle_latched_mode(SystemState *st, uint32_t now_ms,
                                const RawInputs *in,
                                const SensorSnapshot *sens,
                                const HealthStatus *health,
                                EventFlags events,
                                ActuatorCommand *cmd,
                                CoreFlags *flags)
{
    (void)health;
    (void)flags;

    const float low_thresh = PRESSURE_TARGET_PSI - PRESSURE_RECHARGE_DELTA;

    switch (st->submode) {
    case SUB_LATCH_EXECUTE:
        //
        // Build pressure until we hit target, then switch to HOLD.
        //
        if (sens->pressure < PRESSURE_TARGET_PSI) {
            // Still below target → keep building
            cmd_latch_build(cmd);
        } else {
            // Target reached → stop pump and move to HOLD
            cmd_latch_hold(cmd);
            st->submode                 = SUB_LATCH_HOLD;
            st->state_entry_ms          = now_ms;
            st->latch_maintain_active   = false;
            st->latch_maintain_start_ms = 0;
        }
        break;

    case SUB_LATCH_HOLD: {
        //
        // Hold brakes; top up if pressure leaks away, with a small
        // minimum-on-time to avoid PWM chatter.
        //
        if (!st->latch_maintain_active) {
            // Not currently in a top-up burst
            if (sens->pressure < low_thresh) {
                // Start a top-up cycle
                st->latch_maintain_active   = true;
                st->latch_maintain_start_ms = now_ms;
                cmd_latch_maintain(cmd);
            } else {
                // Just hold – no need to pump
                cmd_latch_hold(cmd);
            }
        } else {
            // We're in an active top-up burst
            cmd_latch_maintain(cmd);

            bool min_time_elapsed =
                (now_ms - st->latch_maintain_start_ms) >= LATCH_MAINTAIN_MIN_MS;
            bool back_at_target =
                sens->pressure >= PRESSURE_TARGET_PSI;

            if (min_time_elapsed && back_at_target) {
                // End of burst: stop motor, stay latched
                st->latch_maintain_active   = false;
                st->latch_maintain_start_ms = 0;
                cmd_latch_hold(cmd);
            }
        }

        st->last_norm_mode = NORM_LATCHED;

        // Transitions out of LATCHED
        if (events & EV_BRAKE_OFF) {
            st->mode                    = MODE_IDLE;
            st->submode                 = SUB_IDLE_EXECUTE;
            st->state_entry_ms          = now_ms;
            st->latch_maintain_active   = false;
            st->latch_maintain_start_ms = 0;
        } else if ((events & EV_BLEED_PAUSE_IN) && in->main_supply_ok) {
            st->mode                    = MODE_PAUSE;
            st->submode                 = SUB_PAUSE_HALT;
            st->state_entry_ms          = now_ms;
            st->latch_maintain_active   = false;
            st->latch_maintain_start_ms = 0;
        }
        break;
    }

    default:
        //
        // Safety fallback: if we ever get an unexpected submode while in
        // MODE_LATCHED, treat it as "start latching".
        //
        st->submode                 = SUB_LATCH_EXECUTE;
        st->state_entry_ms          = now_ms;
        st->latch_maintain_active   = false;
        st->latch_maintain_start_ms = 0;
        cmd_latch_build(cmd);
        break;
    }
}


//================== ESTOP ==================

static void handle_estop_mode(SystemState *st, uint32_t now_ms,
                              const RawInputs *in,
                              const SensorSnapshot *sens,
                              const HealthStatus *health,
                              EventFlags events,
                              ActuatorCommand *cmd,
                              CoreFlags *flags)
{
    (void)in;
    (void)health;
    (void)flags;

    switch (st->submode) {

    case SUB_ESTOP_EXECUTE: {
        // Emergency clamp: hard build until we hit target region,
        // then keep building for a short window to avoid bounce.
        bool at_target = pressure_at_or_above_target(sens);

        if (!at_target) {
            cmd_estop_build(cmd);
            st->estop_reached_target_ms = 0;
        } else {
            if (st->estop_reached_target_ms == 0) {
                st->estop_reached_target_ms = now_ms;
            }

            if ((now_ms - st->estop_reached_target_ms) < ESTOP_BUILD_OVERRUN_MS) {
                cmd_estop_build(cmd);
            } else {
                cmd_latch_hold(cmd);   // same "hold" as latched
                st->submode                = SUB_ESTOP_HOLD;
                st->state_entry_ms         = now_ms;
                st->estop_reached_target_ms = 0;
            }
        }
        break;
    }

    case SUB_ESTOP_HOLD:
        // Hold brakes firmly. ESTOP ignores user inputs; only supply return matters.
        cmd_latch_hold(cmd);

        if (events & EV_MAIN_SUPPLY_RETURN) {
            // Go back to last known normal mode
            if (st->last_norm_mode == NORM_IDLE) {
                st->mode    = MODE_IDLE;
                st->submode = SUB_IDLE_EXECUTE;
            } else {
                st->mode    = MODE_LATCHED;
                st->submode = SUB_LATCH_EXECUTE;
            }
            st->state_entry_ms = now_ms;
            st->estop_latched  = false;
        }
        break;

    default:
        st->submode        = SUB_ESTOP_EXECUTE;
        st->state_entry_ms = now_ms;
        cmd_estop_build(cmd);
        break;
    }
}


//================== PAUSE ==================

static void handle_pause_mode(SystemState *st, uint32_t now_ms,
                              const RawInputs *in,
                              const SensorSnapshot *sens,
                              const HealthStatus *health,
                              EventFlags events,
                              ActuatorCommand *cmd,
                              CoreFlags *flags)
{
    (void)sens; (void)health; (void)flags;

    typedef enum {
        BLEED_PHASE_PRIME = 0,
        BLEED_PHASE_SLOW,
        BLEED_PHASE_FAST
    } BleedPhase;

    static BleedPhase s_bleed_phase = BLEED_PHASE_PRIME;
    static uint32_t   s_bleed_phase_entry_ms = 0;

    // Detect submode entry (don’t rely on ms_in_state()==0)
    static SystemSubmode s_prev_pause_sub = SUBMODE_NONE;

    bool entered = (st->submode != s_prev_pause_sub);
    s_prev_pause_sub = st->submode;

    switch (st->submode) {

    case SUB_PAUSE_HALT:
        // Pause halt: motor OFF, valve CLOSED (coil OFF)
        cmd->motor_enable     = false;
        cmd->motor_target_pwm = 0.0f;
        cmd->valve_state      = VALVE_CLOSED;

        if (events & EV_BLEED_PAUSE_OUT) {
            // Exit pause: return to last normal mode
            if (st->last_norm_mode == NORM_IDLE) {
                st->mode    = MODE_IDLE;
                st->submode = SUB_IDLE_EXECUTE;
            } else {
                st->mode    = MODE_LATCHED;
                st->submode = SUB_LATCH_EXECUTE;
            }
            st->state_entry_ms = now_ms;
        } else if (in->brake_on && in->main_supply_ok) {
            // Enter bleed
            st->submode        = SUB_PAUSE_BLEED;
            st->state_entry_ms = now_ms;
        }
        break;

    case SUB_PAUSE_BLEED: {
        // Motor fixed ON during bleed
        cmd->motor_enable     = true;
        cmd->motor_target_pwm = 0.30f;   // tune later

        // On entry, reset phase machine
        if (entered) {
            s_bleed_phase = BLEED_PHASE_PRIME;
            s_bleed_phase_entry_ms = now_ms;
        }

        uint32_t phase_ms = now_ms - s_bleed_phase_entry_ms;

        switch (s_bleed_phase) {

        case BLEED_PHASE_PRIME:
            // Valve CLOSED for prime time
            cmd->valve_state = VALVE_CLOSED;
            if (phase_ms >= BLEED_PRIME_MS) {
                s_bleed_phase = BLEED_PHASE_SLOW;
                s_bleed_phase_entry_ms = now_ms;
            }
            break;

        case BLEED_PHASE_SLOW: {
            bool open = pulse_open(phase_ms, BLEED_SLOW_OPEN_MS, BLEED_SLOW_CLOSED_MS);
            cmd->valve_state = open ? VALVE_OPEN : VALVE_CLOSED;

            if (phase_ms >= BLEED_SLOW_TOTAL_MS) {
                s_bleed_phase = BLEED_PHASE_FAST;
                s_bleed_phase_entry_ms = now_ms;
            }
            break;
        }

        case BLEED_PHASE_FAST: {
            bool open = pulse_open(phase_ms, BLEED_FAST_OPEN_MS, BLEED_FAST_CLOSED_MS);
            cmd->valve_state = open ? VALVE_OPEN : VALVE_CLOSED;

            if (phase_ms >= BLEED_FAST_TOTAL_MS) {
                s_bleed_phase = BLEED_PHASE_SLOW;   // loop
                s_bleed_phase_entry_ms = now_ms;
            }
            break;
        }

        default:
            s_bleed_phase = BLEED_PHASE_PRIME;
            s_bleed_phase_entry_ms = now_ms;
            cmd->valve_state = VALVE_CLOSED;
            break;
        }

        // Exit bleed
        if (!in->brake_on || (events & EV_BLEED_PAUSE_OUT)) {
            st->submode        = SUB_PAUSE_HALT;
            st->state_entry_ms = now_ms;

            s_bleed_phase = BLEED_PHASE_PRIME;
            s_bleed_phase_entry_ms = now_ms;
        }

        break;
    }

    default:
        st->submode        = SUB_PAUSE_HALT;
        st->state_entry_ms = now_ms;
        break;
    }
}


//----------------- PUBLIC API -----------------

// rev 1.0.2: for now, boot straight into IDLE_EXECUTE instead of POST
void mode_manager_init(SystemState *st, NormalMode last_norm_mode)
{
    memset(st, 0, sizeof(*st));

    (void)last_norm_mode;  // Phase 1: we always start in IDLE

    st->mode                    = MODE_IDLE;
    st->submode                 = SUB_IDLE_EXECUTE;
    st->last_norm_mode          = NORM_IDLE;   // treat last normal as idle to start
    st->state_entry_ms          = 0;
    st->estop_latched           = false;
    //debounce of intial pressurisation:
    st->latch_reached_target_ms = 0;
    st->estop_reached_target_ms = 0;
    //debounce of re-pressurise:
    st->latch_maintain_start_ms  = 0;
    st->latch_maintain_active    = false;
}

void mode_manager_tick(SystemState          *st,
                       uint32_t              now_ms,
                       const RawInputs      *inputs,
                       const SensorSnapshot *sens,
                       const HealthStatus   *health,
                       EventFlags            events,
                       ActuatorCommand      *out_cmd,
                       CoreFlags            *core_flags)
{
    // Default outputs
    out_cmd->motor_enable     = false;
    out_cmd->motor_target_pwm = 0.0f;
    out_cmd->valve_state      = VALVE_OPEN;

    // Global priority: main supply dropout → ESTOP
    if (events & EV_MAIN_SUPPLY_DROPOUT) {
        st->mode           = MODE_ESTOP;
        st->submode        = SUB_ESTOP_EXECUTE;
        st->estop_latched  = true;
        st->state_entry_ms = now_ms;
    }

    switch (st->mode) {
    case MODE_POST:
        handle_post_mode(st, now_ms, inputs, sens, health, events, out_cmd, core_flags);
        break;
    case MODE_IDLE:
        handle_idle_mode(st, now_ms, inputs, sens, health, events, out_cmd, core_flags);
        break;
    case MODE_LATCHED:
        handle_latched_mode(st, now_ms, inputs, sens, health, events, out_cmd, core_flags);
        break;
    case MODE_ESTOP:
        handle_estop_mode(st, now_ms, inputs, sens, health, events, out_cmd, core_flags);
        break;
    case MODE_PAUSE:
        handle_pause_mode(st, now_ms, inputs, sens, health, events, out_cmd, core_flags);
        break;
    default:
        st->mode           = MODE_POST;
        st->submode        = SUB_POST_BEGIN;
        st->state_entry_ms = now_ms;
        break;
    }
     // ================= LED behaviour (Phase 1) =================
    bool led_on = false;

    if (st->mode == MODE_PAUSE) {
        if (st->submode == SUB_PAUSE_BLEED) {
            led_on = true;  // solid ON while bleeding
        } else {
            // SUB_PAUSE_HALT blink: 1s ON, 2s OFF repeating (3s period)
            uint32_t phase = now_ms % 3000U;
            led_on = (phase < 1000U);
        }
    }

    actuator_led_set(led_on);

    // Phase 1: ignore health for now, just keep estop flag wired through.
    core_flags->err_fluid = false;
    core_flags->estop_1   = st->estop_latched;
}
