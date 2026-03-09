/*
    D. Perryman
    Parkbrake 5.1
    current rev: 1.0.3
    history:
    1.0.1 - basic GPIO input config + edge-based EventFlags
    1.0.2 - add debug logging for events to help bench testing
    1.0.3 - phase 2 cleanup: clarified comments, unified style,
            confirmed correct event model, no behavioural changes.

    This module provides:
      - inputs_init(): configure digital input pins
      - inputs_poll(): sample inputs each control tick (10 ms)
                       and return an EventFlags bitmask

    RawInputs holds the live state.
    EventFlags provide event-level transitions for the FSM.
*/

#include "inputs.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <inttypes.h>

static const char *TAG_IN = "inputs";


// ---------------------------------------------------------------------------
// GPIO mapping (confirmed in hardware)
// ---------------------------------------------------------------------------
// All inputs use internal pull-ups, active-high logic.
//
// GPIO_MAIN_SUPPLY : HIGH = supply OK
// GPIO_BRAKE_ON    : HIGH = brake-on switch pressed
// GPIO_BRAKE_OFF   : HIGH = brake-off switch pressed
// GPIO_BLEED_PAUSE : HIGH = bleed/pause toggle
// GPIO_FLUID_LEVEL : HIGH = low-fluid detected
//
// NOTE: backup_supply_ok is still stubbed (always true).
// ---------------------------------------------------------------------------

#define GPIO_MAIN_SUPPLY   GPIO_NUM_22
#define GPIO_BRAKE_ON      GPIO_NUM_19
#define GPIO_BRAKE_OFF     GPIO_NUM_18
#define GPIO_BLEED_PAUSE   GPIO_NUM_5
#define GPIO_FLUID_LEVEL   GPIO_NUM_27


// Previous stable sample for edge detection
static RawInputs s_prev       = {0};
static bool      s_prev_valid = false;


// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
void inputs_init(void)
{
    ESP_LOGI(TAG_IN, "Configuring input GPIOs");

    gpio_config_t io = {
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    // Configure all input pins
    io.pin_bit_mask =
          (1ULL << GPIO_MAIN_SUPPLY)
        | (1ULL << GPIO_BRAKE_ON)
        | (1ULL << GPIO_BRAKE_OFF)
        | (1ULL << GPIO_BLEED_PAUSE)
        | (1ULL << GPIO_FLUID_LEVEL);

    gpio_config(&io);

    s_prev_valid = false;
}


// ---------------------------------------------------------------------------
// Raw sampling
// ---------------------------------------------------------------------------
static void read_raw_inputs(RawInputs *in)
{
    in->main_supply_ok   = gpio_get_level(GPIO_MAIN_SUPPLY);
    in->backup_supply_ok = true;  // TODO: real backup supply input if present

    in->brake_on    = gpio_get_level(GPIO_BRAKE_ON);
    in->brake_off   = gpio_get_level(GPIO_BRAKE_OFF);
    in->bleed_pause = gpio_get_level(GPIO_BLEED_PAUSE);

    // Fluid sensor: HIGH = low fluid
    in->fluid_low   = gpio_get_level(GPIO_FLUID_LEVEL);
}


// ---------------------------------------------------------------------------
// Edge-based events
// ---------------------------------------------------------------------------
static EventFlags compute_events(const RawInputs *curr,
                                 const RawInputs *prev)
{
    EventFlags ev = EV_NONE;

    // Main supply
    if ( prev->main_supply_ok && !curr->main_supply_ok ) ev |= EV_MAIN_SUPPLY_DROPOUT;
    if (!prev->main_supply_ok &&  curr->main_supply_ok ) ev |= EV_MAIN_SUPPLY_RETURN;

    // Brake controls
    if (!prev->brake_on  && curr->brake_on ) ev |= EV_BRAKE_ON;
    if (!prev->brake_off && curr->brake_off) ev |= EV_BRAKE_OFF;

    // Bleed/pause toggle
    if (!prev->bleed_pause && curr->bleed_pause) ev |= EV_BLEED_PAUSE_IN;
    if ( prev->bleed_pause && !curr->bleed_pause) ev |= EV_BLEED_PAUSE_OUT;

    // Fluid level
    if (!prev->fluid_low && curr->fluid_low) ev |= EV_FLUID_LOW;
    if ( prev->fluid_low && !curr->fluid_low) ev |= EV_FLUID_OK;

    return ev;
}


// ---------------------------------------------------------------------------
// Main poll function (called every 10 ms from control_task)
// ---------------------------------------------------------------------------
EventFlags inputs_poll(RawInputs *out_inputs, uint32_t now_ms)
{
    (void)now_ms; // reserved for future debouncing

    RawInputs curr = {0};
    read_raw_inputs(&curr);

    EventFlags ev = EV_NONE;

    if (!s_prev_valid) {
        // First sample has no edges
        s_prev       = curr;
        s_prev_valid = true;
    } else {
        ev    = compute_events(&curr, &s_prev);
        s_prev = curr;
    }

    *out_inputs = curr;

    if (ev != EV_NONE) {
        ESP_LOGI(TAG_IN,
                 "events=0x%08" PRIx32
                 " [sup_ok=%d brk_on=%d brk_off=%d pause=%d fluid_low=%d]",
                 (uint32_t)ev,
                 curr.main_supply_ok,
                 curr.brake_on,
                 curr.brake_off,
                 curr.bleed_pause,
                 curr.fluid_low);
    }

    return ev;
}
