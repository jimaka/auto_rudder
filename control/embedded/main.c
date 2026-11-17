/* FreeRTOS integration skeleton: NOT commissioned or ready for vessel operation.
 * Board hooks in ship_platform.h are intentionally not implemented. An independent
 * steering safety/authority system and vessel-specific verification are mandatory.
 * Add this file instead of CubeMX's main.c, or integrate the task into that main.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "ship_platform.h"
#include <math.h>
#include <string.h>

#ifndef SHIP_CONTROL_TASK_STACK_WORDS
#define SHIP_CONTROL_TASK_STACK_WORDS 2048U /* placeholder; measure on target */
#endif
#ifndef SHIP_CONTROL_TASK_PRIORITY
#define SHIP_CONTROL_TASK_PRIORITY (tskIDLE_PRIORITY + 2U)
#endif

static autopilot_core_t ap;
static ship_config_t config;

static void fail(ship_fault_t reason) {
    ship_platform_inhibit();
    ship_platform_fault(reason);
}

static bool config_valid(const ship_config_t *c) {
    size_t i;
    if (!c->period_us || c->period_us % 1000U != 0U ||
        !c->min_cycle_us || c->min_cycle_us > c->period_us ||
        c->max_cycle_us < c->period_us || c->max_sensor_age_us == 0U ||
        c->gain_count == 0U || c->gain_count > GAIN_SCHEDULE_MAX_POINTS ||
        !gain_schedule_validate_table(c->gains, c->gain_count) ||
        !isfinite(c->pd.dt) || fabs(c->pd.dt - c->period_us / 1000000.0) > 1e-9)
        return false;
    for (i = 0; i < c->gain_count; ++i) {
        if (c->gains[i].speed_min < 0.0) return false;
    }
    return true;
}

static bool input_valid(const ship_input_t *in) {
    size_t i;
    bool covered = false;
    const sensor_input_t *s = &in->sensor;
    if (!isfinite(s->headingDeg) || !isfinite(s->rateDegS) ||
        !isfinite(s->rudderDeg) || !isfinite(s->speedKn) ||
        !isfinite(in->target_heading_deg) || s->speedKn < 0.0 ||
        s->seaState < 0 || s->seaState > 3 ||
        fabs(s->rudderDeg) > config.pd.dMax ||
        in->heading_age_us > config.max_sensor_age_us ||
        in->rate_age_us > config.max_sensor_age_us ||
        in->rudder_age_us > config.max_sensor_age_us ||
        in->speed_age_us > config.max_sensor_age_us) return false;
    /* Do not use gain_schedule's default or edge extrapolation outside the
     * explicitly configured operating envelope. */
    for (i = 0; i < config.gain_count; ++i) {
        const gain_point_t *g = &config.gains[i];
        if (g->sea_state == s->seaState && s->speedKn >= g->speed_min &&
            s->speedKn <= g->speed_max) covered = true;
    }
    return covered;
}

static void control_task(void *arg) {
    TickType_t last_wake, period_ticks;
    uint32_t previous_us;
    bool running = false, saw_manual = false;
    (void)arg;
    memset(&config, 0, sizeof(config));
    if (!ship_platform_load_config(&config) || !config_valid(&config)) {
        fail(SHIP_FAULT_CONFIG); vTaskDelete(NULL); return;
    }
    period_ticks = pdMS_TO_TICKS(config.period_us / 1000U);
    if (!period_ticks || (uint64_t)period_ticks * 1000000ULL !=
                         (uint64_t)config.period_us * configTICK_RATE_HZ) {
        fail(SHIP_FAULT_CONFIG); vTaskDelete(NULL); return;
    }
    autopilot_core_init(&ap);
    if (!pd_controller_try_set_params(&ap.pd_, &config.pd) ||
        !gain_schedule_set_table(autopilot_core_schedule_mut(&ap),
                                 config.gains, config.gain_count)) {
        fail(SHIP_FAULT_CONFIG); vTaskDelete(NULL); return;
    }
    /* Disable online gain changes for all nonnegative validated speeds. */
    {
        auto_tuner_params_t p = *auto_tuner_params(autopilot_core_tuner(&ap));
        p.highSpeedDeactivateKn = -1.0;
        autopilot_core_set_tuner_params(&ap, &p);
    }
    ship_platform_inhibit();
    last_wake = xTaskGetTickCount();
    previous_us = ship_platform_monotonic_us();
    for (;;) {
        ship_input_t in;
        autopilot_output_t out;
        uint32_t now, elapsed;
        vTaskDelayUntil(&last_wake, period_ticks);
        now = ship_platform_monotonic_us();
        elapsed = now - previous_us;
        previous_us = now;
        if (elapsed < config.min_cycle_us || elapsed > config.max_cycle_us) {
            fail(SHIP_FAULT_TIMING); break;
        }
        memset(&in, 0, sizeof(in));
        if (!ship_platform_read(&in)) { fail(SHIP_FAULT_INPUT); break; }
        if (!in.auto_requested) {
            ship_platform_inhibit();
            if (running) autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            running = false;
            saw_manual = true;
            continue;
        }
        if (!saw_manual || !in.operator_authorized || !in.steering_ready ||
            !input_valid(&in)) { fail(SHIP_FAULT_INPUT); break; }
        if (!running) {
            autopilot_core_set_heading_ref(&ap, in.target_heading_deg);
            autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
            running = true;
        } else {
            autopilot_core_set_heading_ref(&ap, in.target_heading_deg);
        }
        out = autopilot_core_step_checked(&ap, &in.sensor, elapsed / 1000000.0);
        if (!out.valid || out.status != AP_CONTROL_OK || !isfinite(out.rudderCmdDeg) ||
            fabs(out.rudderCmdDeg) > config.pd.dMax) {
            fail(SHIP_FAULT_CONTROL); break;
        }
        if ((uint32_t)(ship_platform_monotonic_us() - now) >= config.period_us) {
            fail(SHIP_FAULT_TIMING); break;
        }
        if (!ship_platform_command(out.rudderCmdDeg)) {
            fail(SHIP_FAULT_OUTPUT); break;
        }
    }
    /* Fault latched: no automatic restart or retained-command forwarding. */
    vTaskDelete(NULL);
}

int main(void) {
    /* Hardware must remain inhibited even if initialization or scheduler fails. */
    if (!ship_platform_init()) {
        fail(SHIP_FAULT_INIT);
        for (;;) { }
    }
    ship_platform_inhibit();
    if (xTaskCreate(control_task, "ship_control", SHIP_CONTROL_TASK_STACK_WORDS,
                    NULL, SHIP_CONTROL_TASK_PRIORITY, NULL) != pdPASS) {
        fail(SHIP_FAULT_INIT);
        for (;;) { }
    }
    vTaskStartScheduler();
    fail(SHIP_FAULT_SCHEDULER);
    for (;;) { }
}
