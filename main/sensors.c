/*
 * Dale Perryman
 * Parkbrake 5.1
 * sensors.c rev 1.0.5
 *
 * 1.0.1 - basic ADC1 legacy driver stub + zero snapshot
 * 1.0.2 - assign channels to pressure/current/temp/voltage
 * 1.0.3 - add engineering-unit conversion for pressure + manifold temp
 * 1.0.4 - add PCNT-based motor RPM measurement
 * 1.0.5 - Phase 2 cleanup: clarified ADC notes, init logging,
 *         improved comments, no functional changes
 */

#include "sensors.h"

#include "esp_log.h"
#include "driver/adc.h"      // legacy ADC1 driver (deprecated)
#include "driver/pcnt.h"
#include "esp_adc_cal.h"

static const char *TAG = "sensors";

static esp_adc_cal_characteristics_t s_adc_chars;
static bool s_adc_cal_inited = false;
// ==========================================================================
// ADC1 CHANNEL → BOARD MAPPING
// ==========================================================================
#define ADC_CH_PRESSURE        ADC1_CHANNEL_0   // GPIO36  pressure/psi
#define ADC_CH_CURRENT         ADC1_CHANNEL_3   // GPIO39  motor current (AIN180A3)
#define ADC_CH_TEMP_MANIFOLD   ADC1_CHANNEL_6   // GPIO34  LMT87 manifold temp
#define ADC_CH_MOTOR_VOLT      ADC1_CHANNEL_7   // GPIO35  HCNR motor voltage

// ==========================================================================
// ENCODER CONFIG
// ==========================================================================
#define GPIO_ENC_A             25
#define ENCODER_CPR            12.0f

#define ENCODER_PCNT_UNIT      PCNT_UNIT_0
#define ENCODER_PCNT_CHANNEL   PCNT_CHANNEL_0

// ==========================================================================
// ANALOG SCALING CONSTANTS (Phase 2 values)
// ==========================================================================
#define ADC_REF_VOLT           3.3f
#define ADC_COUNTS_FULL        4095.0f

// Pressure transducer calibration
// psi = PRESSURE_GAIN_PSI_PER_V * (v - PRESSURE_V_OFFSET)
//
// Initial guess based on "2000 psi @ 3.0 V" and ~0 psi near 0 V:
//   gain ≈ 2000 / 3 ≈ 666.7 psi/V, offset ≈ 0.0 V
#define PRESSURE_GAIN_PSI_PER_V   (2000.0f / 3.0f)  // ≈ 666.7 psi/V
#define PRESSURE_V_OFFSET         0.0f              // tweak after calibration

static float s_press_v_zero = 0.0f;
static bool s_press_zero_set = false;

// LMT87 slope/intercept (rough)
#define LMT87_SLOPE_V_PER_C   (-0.0137f)
#define LMT87_VOLT_AT_0C       1.290f

// ==========================================================================
// STATE
// ==========================================================================
static bool s_inited = false;
static bool s_pcnt_inited = false;

// Forward declaration
static void encoder_pcnt_init(void);

// ==========================================================================
// INIT
// ==========================================================================
void sensors_init(void)
{
    if (s_inited)
        return;

    ESP_LOGI(TAG,
             "Init ADC + PCNT | P:CH0 C:CH3 T:CH6 Vm:CH7 ENC:GPIO%d",
             GPIO_ENC_A);

    adc1_config_width(ADC_WIDTH_BIT_12);

    adc1_config_channel_atten(ADC_CH_PRESSURE,      ADC_ATTEN_DB_11);
    adc1_config_channel_atten(ADC_CH_CURRENT,       ADC_ATTEN_DB_11);
    adc1_config_channel_atten(ADC_CH_TEMP_MANIFOLD, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(ADC_CH_MOTOR_VOLT,    ADC_ATTEN_DB_11);

    encoder_pcnt_init();
    
    esp_adc_cal_value_t t = esp_adc_cal_characterize(
        ADC_UNIT_1,
        ADC_ATTEN_DB_11,
        ADC_WIDTH_BIT_12,
        0,                 // use eFuse Vref if present
        &s_adc_chars
    );
    ESP_LOGI(TAG, "ADC cal: type=%d (0=default,1=eFuseVref,2=eFuseTP)", (int)t);

    s_adc_cal_inited = true;

    s_inited = true;
}

// ==========================================================================
// ENCODER SETUP
// ==========================================================================
static void encoder_pcnt_init(void)
{
    if (s_pcnt_inited)
        return;

    ESP_LOGI(TAG, "Configuring PCNT for encoder @ GPIO%d", GPIO_ENC_A);

    pcnt_config_t pcfg = {
        .pulse_gpio_num = GPIO_ENC_A,
        .ctrl_gpio_num  = PCNT_PIN_NOT_USED,
        .unit           = ENCODER_PCNT_UNIT,
        .channel        = ENCODER_PCNT_CHANNEL,
        .lctrl_mode     = PCNT_MODE_KEEP,
        .hctrl_mode     = PCNT_MODE_KEEP,
        .pos_mode       = PCNT_COUNT_INC,
        .neg_mode       = PCNT_COUNT_DIS,
        .counter_h_lim  = 32767,
        .counter_l_lim  = 0,
    };

    if (pcnt_unit_config(&pcfg) != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_unit_config FAILED");
        return;
    }

    pcnt_counter_pause(ENCODER_PCNT_UNIT);
    pcnt_counter_clear(ENCODER_PCNT_UNIT);
    pcnt_counter_resume(ENCODER_PCNT_UNIT);

    s_pcnt_inited = true;
}

// ==========================================================================
// HELPERS
// ==========================================================================
static inline float adc_counts_to_volts(int raw)
{
    if (!s_adc_cal_inited) return 0.0f;
    uint32_t mv = esp_adc_cal_raw_to_voltage((uint32_t)raw, &s_adc_chars);
    return (float)mv / 1000.0f;
}

static inline float volts_to_psi(float v)
{
    float psi = PRESSURE_GAIN_PSI_PER_V * (v - PRESSURE_V_OFFSET);
    if (psi < 0.0f) psi = 0.0f;
    return psi;
}

static inline float volts_to_lmt87_temp_c(float v)
{
    return (v - LMT87_VOLT_AT_0C) / LMT87_SLOPE_V_PER_C;
}

static inline float pressure_zero_correct(float v_p, uint32_t now_ms)
{
    // Learn the ADC "floor" voltage for the pressure channel at boot.
    // This fixes the common case: raw=0 but v ~= 0.1V from calibration.
    (void)now_ms;

    if (!s_press_zero_set) {
        static float acc = 0.0f;
        static int   n   = 0;

        acc += v_p;
        n++;

        // ~0.5s worth if your control tick is 10ms
        if (n >= 50) {
            s_press_v_zero   = acc / (float)n;
            s_press_zero_set = true;
            ESP_LOGW(TAG, "Pressure zero learned: v_zero=%.4f V", (double)s_press_v_zero);
        }
    }

    float v_corr = v_p - s_press_v_zero;
    if (v_corr < 0.0f) v_corr = 0.0f;
    return v_corr;
}


// ==========================================================================
// POLL
// ==========================================================================
void sensors_poll(SensorSnapshot *s, uint32_t now_ms)
{
    (void)now_ms;

    if (!s_inited)
        sensors_init();

    // --- ADC ---
    int raw_p  = adc1_get_raw(ADC_CH_PRESSURE);
    int raw_i  = adc1_get_raw(ADC_CH_CURRENT);
    int raw_t  = adc1_get_raw(ADC_CH_TEMP_MANIFOLD);
    int raw_vm = adc1_get_raw(ADC_CH_MOTOR_VOLT);

    float v_p  = adc_counts_to_volts(raw_p);
    float v_i  = adc_counts_to_volts(raw_i);
    float v_t  = adc_counts_to_volts(raw_t);
    float v_vm = adc_counts_to_volts(raw_vm);

    float v_p_corr = pressure_zero_correct(v_p, now_ms);

    static uint32_t last_dbg = 0;
    if (now_ms - last_dbg >= 500) {
        ESP_LOGI("sensors", "PRESS raw=%d v=%.4f v0=%.4f vc=%.4f psi=%.1f",
                raw_p,
                (double)v_p,
                (double)s_press_v_zero,
                (double)v_p_corr,
                (double)s->pressure);
        last_dbg = now_ms;
    }


    s->pressure       = volts_to_psi(v_p_corr);
    s->temp_manifold  = volts_to_lmt87_temp_c(v_t);

    // Phase-2 placeholder conversions
    s->motor_current = (v_i / ADC_REF_VOLT) * 40.0f;    // temporary
    s->motor_voltage = (v_vm / ADC_REF_VOLT) * 15.0f;   // temporary

    // --- Encoder RPM ---
    static int32_t  last_count   = 0;
    static uint32_t last_time_ms = 0;
    float rpm = 0.0f;

    int16_t pcnt_val = 0;
    if (s_pcnt_inited)
        pcnt_get_counter_value(ENCODER_PCNT_UNIT, &pcnt_val);

    if (last_time_ms != 0 && now_ms > last_time_ms) {
        int32_t curr = pcnt_val;
        int32_t dc   = curr - last_count;
        uint32_t dt  = now_ms - last_time_ms;

        if (dt > 0 && dc >= 0) {
            float revs = (float)dc / ENCODER_CPR;
            rpm = revs * (1000.0f / dt) * 60.0f;
        }

        last_count = curr;
    } else {
        last_count = pcnt_val;
    }

    last_time_ms = now_ms;

    s->motor_rpm_A      = rpm;
    s->motor_rpm_B      = 0.0f;
    s->temp_electronics = 0.0f;
}
