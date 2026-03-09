/*
Dale Perryman
Parkbrake 5.1
current rev: 1.0.6
history:
1.0.1 - initial skeleton with inline input/actuator helpers
1.0.2 - moved IO helpers to inputs.c/actuator.c, simplified control_task
1.0.3 - call sensors_init() + sensors_poll()
1.0.4 - patched control task sensor handlers
1.0.5 - cleanup and tidy
1.0.6 - integrated health.c and checks health
1.0.7 - Comment out and disablied health as voltage measure sensor is phyically removed from this generate of electronics.


main.c is the top-level glue:
- boots the system
- initializes inputs, sensors, actuators
- runs control_task() at 10 ms, which:
    * polls inputs + sensors
    * calls mode_manager_tick()
    * applies ActuatorCommand via actuator_apply()
*/

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "control_types.h"
#include "mode_manager.h"
#include "inputs.h"
#include "actuator.h"
#include "sensors.h"
#include "health.h"


static const char *TAG = "main";


// Main control task (Core 1)
static void control_task(void *arg) {
    (void)arg;

    SystemState     st;
    RawInputs       inputs = (RawInputs){0};
    SensorSnapshot  sens   = (SensorSnapshot){0};
    HealthStatus    health = (HealthStatus){0};
    ActuatorCommand cmd    = (ActuatorCommand){0};
    CoreFlags       cflags = (CoreFlags){0};

    static uint32_t last_log = 0;
    static uint32_t last_mode_log_ms = 0;
    static int last_mode = -1;
    static int last_sub  = -1;

    // TODO: load last_norm_mode from NVM; default to IDLE for now
    mode_manager_init(&st, NORM_IDLE);

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10)); // 10 ms control tick
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        // Read sensors
        sensors_poll(&sens, now_ms);

        // Periodic sensor debug log (1 Hz) - for bring-up & calibration
        if (now_ms - last_log >= 1000) {
            ESP_LOGI("CTRL",
                     "P=%.1f psi I=%.2f A Vm=%.2f V Tm=%.1f CRPM=%.0f",
                     sens.pressure,
                     sens.motor_current,
                     sens.motor_voltage,
                     sens.temp_manifold,
                     sens.motor_rpm_A);
            last_log = now_ms;
        }

        // Update health model (simple rev 1.0.1 checks for now)
        // commented out for now 
        // health_update(&health, &sens, &inputs, &st, now_ms);


        // Read inputs + events
        EventFlags ev = inputs_poll(&inputs, now_ms);

        // Run the state machine
        mode_manager_tick(&st, now_ms, &inputs, &sens, &health, ev, &cmd, &cflags);

        // Drive outputs
        actuator_apply(&cmd);

        bool mode_changed = ((int)st.mode != last_mode) || ((int)st.submode != last_sub);
        if (mode_changed || (now_ms - last_mode_log_ms >= 250)) { // 250ms heartbeat
            ESP_LOGI(TAG,
                "t=%u mode=%d sub=%d P=%.1fpsi I=%.2fA Vm=%.2fV Tm=%.1fC RPM=%.0f "
                "cmd{en=%d pwm=%.2f v=%d}",
                (unsigned)now_ms,
                st.mode, st.submode,
                sens.pressure,
                sens.motor_current,
                sens.motor_voltage,
                sens.temp_manifold,
                sens.motor_rpm_A,
                cmd.motor_enable,
                (double)cmd.motor_target_pwm,
                (int)cmd.valve_state
            );
        last_mode_log_ms = now_ms;
        last_mode = (int)st.mode;
        last_sub  = (int)st.submode;
        }
    }
}
void app_main(void) {
    ESP_LOGI(TAG, "Park brake controller starting…");

    inputs_init();
    actuator_init();
    sensors_init();

    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 5, NULL, 1);
}
