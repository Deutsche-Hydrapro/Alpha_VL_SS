/*
 * Dale Perryman
 * Parkbrake 5.1
 * actuator.c rev 1.0.7-fix
 *
 * Fixes:
 *  - No nested functions (LED helpers moved to file-scope)
 *  - Correct LED init guard
 *  - Remove duplicate actuator_led_set()
 *  - Clean braces / structure so linker always sees actuator_apply()
 */

#include "actuator.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "actuator";

// ===================== PIN / PWM CONFIG =====================
//
// WROVER:
//   GPIO16/17 not usable (PSRAM). Using safe pins.
//
#define GPIO_MOTOR_PWM     14
#define GPIO_VALVE         13
#define GPIO_LED            4

// LEDC configuration
#define PWM_FREQ_HZ        20000
#define PWM_TIMER          LEDC_TIMER_0
#define PWM_MODE           LEDC_HIGH_SPEED_MODE
#define PWM_CHANNEL        LEDC_CHANNEL_0
#define PWM_DUTY_RES       LEDC_TIMER_9_BIT   // 0..511

static const uint32_t PWM_MAX_DUTY = (1U << PWM_DUTY_RES) - 1U;

static bool s_inited = false;
static bool s_led_inited = false;

// ============================================================
// LED HELPERS (file-scope, not nested!)
// ============================================================
static void actuator_led_init(void)
{
    if (s_led_inited) {
        return;
    }

    esp_err_t err = gpio_reset_pin(GPIO_LED);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_reset_pin(LED GPIO%d) failed: %d", GPIO_LED, (int)err);
    }

    err = gpio_set_direction(GPIO_LED, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_set_direction(LED GPIO%d) failed: %d", GPIO_LED, (int)err);
    }

    gpio_set_level(GPIO_LED, 0); // default OFF
    s_led_inited = true;
}

void actuator_led_set(bool on)
{
    if (!s_led_inited) {
        actuator_led_init();
    }
    gpio_set_level(GPIO_LED, on ? 1 : 0);
}

// ============================================================
// INIT
// ============================================================
void actuator_init(void)
{
    if (s_inited) {
        return;
    }

    ESP_LOGI(TAG,
             "Init actuator: motor PWM(GPIO%d) valve(GPIO%d) LED(GPIO%d) freq=%dHz res=%dbit",
             GPIO_MOTOR_PWM, GPIO_VALVE, GPIO_LED, PWM_FREQ_HZ, PWM_DUTY_RES);

    esp_err_t err;

    // ----- Valve GPIO -----
    err = gpio_reset_pin(GPIO_VALVE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_reset_pin(GPIO%d) failed: %d", GPIO_VALVE, (int)err);
    }

    err = gpio_set_direction(GPIO_VALVE, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_set_direction(GPIO%d) failed: %d", GPIO_VALVE, (int)err);
    }

    // Default safe state: valve OPEN (dump) -> (electrical level depends on your inversion later)
    gpio_set_level(GPIO_VALVE, 0);

    // ----- LEDC Timer -----
    ledc_timer_config_t tcfg = {
        .speed_mode      = PWM_MODE,
        .duty_resolution = PWM_DUTY_RES,
        .timer_num       = PWM_TIMER,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };

    err = ledc_timer_config(&tcfg);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "LEDC timer OK");
    } else {
        ESP_LOGE(TAG, "ledc_timer_config FAILED: %d", (int)err);
    }

    // ----- LEDC Channel -----
    ledc_channel_config_t cconf = {
        .gpio_num            = GPIO_MOTOR_PWM,
        .speed_mode          = PWM_MODE,
        .channel             = PWM_CHANNEL,
        .timer_sel           = PWM_TIMER,
        .duty                = 0,
        .hpoint              = 0,
        .intr_type           = LEDC_INTR_DISABLE,
        .flags.output_invert = 0,
    };

    err = ledc_channel_config(&cconf);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "LEDC channel OK");
    } else {
        ESP_LOGE(TAG, "ledc_channel_config FAILED: %d", (int)err);
    }

    // Start LED subsystem too (safe)
    actuator_led_init();

    s_inited = true;
}

// ============================================================
// APPLY COMMAND
// ============================================================
void actuator_apply(const ActuatorCommand *cmd)
{
    if (!s_inited) {
        actuator_init();
    }

    static uint32_t last_log_ms = 0;
    uint32_t now_ms = esp_log_timestamp();

    // ----- PWM calculation -----
    float duty_f = cmd->motor_target_pwm;
    if (duty_f < 0.0f) duty_f = 0.0f;
    if (duty_f > 1.0f) duty_f = 1.0f;
    if (!cmd->motor_enable) duty_f = 0.0f;

    uint32_t duty_raw = (uint32_t)(duty_f * (float)PWM_MAX_DUTY + 0.5f);

    // ----- Apply PWM -----
    esp_err_t err = ledc_set_duty(PWM_MODE, PWM_CHANNEL, duty_raw);
    if (err == ESP_OK) {
        err = ledc_update_duty(PWM_MODE, PWM_CHANNEL);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ledc_update_duty FAILED: %d", (int)err);
        }
    } else {
        ESP_LOGE(TAG, "ledc_set_duty FAILED: %d", (int)err);
    }

    // ----- Valve control -----
    // You said: "When valve pin is high, the valve will open."
    // So: VALVE_OPEN => GPIO HIGH, VALVE_CLOSED => GPIO LOW
    int valve_level = (cmd->valve_state == VALVE_OPEN) ? 1 : 0;
    gpio_set_level(GPIO_VALVE, valve_level);

    // ----- Debug -----
    if (now_ms - last_log_ms >= 1000) {
        ESP_LOGI(TAG,
                 "apply: t=%u ms en=%d pwm=%.2f (%lu/%lu) valve_gpio=%d",
                 (unsigned)now_ms,
                 (int)cmd->motor_enable,
                 (double)cmd->motor_target_pwm,
                 (unsigned long)duty_raw,
                 (unsigned long)PWM_MAX_DUTY,
                 valve_level);
        last_log_ms = now_ms;
    }
}
