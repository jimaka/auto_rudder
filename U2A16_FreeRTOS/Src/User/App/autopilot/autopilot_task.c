/* autopilot_task.c
 * 自动舵控制任务：20 ms 周期闭环，故障闭锁不复位。
 * 流程与失效语义参照 control/embedded/main.c 骨架，差异：
 *   - xTaskCreateStatic 静态创建（本工程 configSUPPORT_DYNAMIC_ALLOCATION=0）；
 *   - 输入失效/周期抖动立即禁止输出并转 MANUAL，经连续故障计数
 *     （阈值 AP_FAULT_LATCH_LIMIT）后闭锁；恢复 AUTO 前须重新观察到 MANUAL；
 *   - 控制/输出/计算超时属硬故障，单次即闭锁（与骨架一致）；
 *   - 闭锁后任务驻留于 MANUAL 监控循环（保持禁止输出），不删除不自动复位。
 * 安全前提：本任务不含独立的操舵安全/授权系统，装船前必须另行配备并验证。
 */
#include "FreeRTOS.h"
#include "task.h"

#include "autopilot_task.h"
#include "ship_platform.h"

#include <math.h>
#include <string.h>

#define AP_CONTROL_TASK_STACK_WORDS 2048u   /* 与骨架一致，上板后须实测高水位 */
#define AP_CONTROL_TASK_PRIORITY    (tskIDLE_PRIORITY + 3u)  /* 3，上限 configMAX_PRIORITIES=4 */
#define AP_FAULT_LATCH_LIMIT        3u      /* 连续软故障拍数阈值 */

/* 约 75 KB（autopilot_core_t 含 auto_tuner 环形缓冲），必须静态全局，禁止上栈。 */
static autopilot_core_t ap;
static ship_config_t config;
static StaticTask_t ap_tcb;
static StackType_t ap_stack[AP_CONTROL_TASK_STACK_WORDS];

static void fail(ship_fault_t reason)
{
    ship_platform_inhibit();
    ship_platform_fault(reason);
}

/* 配置合法性检查（同骨架 config_valid）。 */
static bool config_valid(const ship_config_t *c)
{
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

/* 输入有效性/时效检查（同骨架 input_valid）：
 * 不对显式配置包线之外的船速/海况使用默认或边缘外推增益。 */
static bool input_valid(const ship_input_t *in)
{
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
    for (i = 0; i < config.gain_count; ++i) {
        const gain_point_t *g = &config.gains[i];
        if (g->sea_state == s->seaState && s->speedKn >= g->speed_min &&
            s->speedKn <= g->speed_max) covered = true;
    }
    return covered;
}

static void ap_control_task(void *arg)
{
    TickType_t last_wake, period_ticks = 0;
    uint32_t previous_us = 0;
    bool running = false, saw_manual = false, latched = false;
    unsigned int fault_count = 0;
    (void)arg;

    memset(&config, 0, sizeof(config));
    if (!ship_platform_init()) {
        fail(SHIP_FAULT_INIT);
        latched = true;
    }
    if (!latched && (!ship_platform_load_config(&config) || !config_valid(&config))) {
        fail(SHIP_FAULT_CONFIG);
        latched = true;
    }
    if (!latched) {
        period_ticks = pdMS_TO_TICKS(config.period_us / 1000U);
        if (!period_ticks || (uint64_t)period_ticks * 1000000ULL !=
                             (uint64_t)config.period_us * configTICK_RATE_HZ) {
            fail(SHIP_FAULT_CONFIG);
            latched = true;
        }
    }
    if (!period_ticks) period_ticks = pdMS_TO_TICKS(20u);  /* 配置无效时闭锁监控的固定节拍 */
    if (!latched) {
        autopilot_core_init(&ap);
        if (!pd_controller_try_set_params(&ap.pd_, &config.pd) ||
            !gain_schedule_set_table(autopilot_core_schedule_mut(&ap),
                                     config.gains, config.gain_count)) {
            fail(SHIP_FAULT_CONFIG);
            latched = true;
        }
        /* 关闭在线增益变更（所有非负船速均停用自动调参）。 */
        auto_tuner_params_t p = *auto_tuner_params(autopilot_core_tuner(&ap));
        p.highSpeedDeactivateKn = -1.0;
        autopilot_core_set_tuner_params(&ap, &p);
    }
    ship_platform_inhibit();
    last_wake = xTaskGetTickCount();
    if (!latched) previous_us = ship_platform_monotonic_us();
    for (;;) {
        ship_input_t in;
        autopilot_output_t out;
        uint32_t now, elapsed;
        vTaskDelayUntil(&last_wake, period_ticks);
        if (latched) {
            /* 闭锁态：驻留 MANUAL 监控，保持禁止输出，不自动复位。 */
            ship_platform_inhibit();
            continue;
        }
        now = ship_platform_monotonic_us();
        elapsed = now - previous_us;
        previous_us = now;
        if (elapsed < config.min_cycle_us || elapsed > config.max_cycle_us) {
            ship_platform_inhibit();
            autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            running = false;
            saw_manual = false;
            if (++fault_count >= AP_FAULT_LATCH_LIMIT) { fail(SHIP_FAULT_TIMING); latched = true; }
            continue;
        }
        memset(&in, 0, sizeof(in));
        if (!ship_platform_read(&in)) {
            ship_platform_inhibit();
            autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            running = false;
            saw_manual = false;
            if (++fault_count >= AP_FAULT_LATCH_LIMIT) { fail(SHIP_FAULT_INPUT); latched = true; }
            continue;
        }
        if (!in.auto_requested) {
            ship_platform_inhibit();
            if (running) autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            running = false;
            saw_manual = true;
            fault_count = 0;
            continue;
        }
        if (!saw_manual) {
            ship_platform_inhibit();
            continue;
        }
        if (!in.operator_authorized || !in.steering_ready || !input_valid(&in)) {
            ship_platform_inhibit();
            autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            running = false;
            saw_manual = false;
            if (++fault_count >= AP_FAULT_LATCH_LIMIT) { fail(SHIP_FAULT_INPUT); latched = true; }
            continue;
        }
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
            fail(SHIP_FAULT_CONTROL);   /* 控制输出异常：硬故障，单次闭锁 */
            latched = true;
            continue;
        }
        if ((uint32_t)(ship_platform_monotonic_us() - now) >= config.period_us) {
            fail(SHIP_FAULT_TIMING);    /* 计算超时：硬故障 */
            latched = true;
            continue;
        }
        if (!ship_platform_command(out.rudderCmdDeg)) {
            fail(SHIP_FAULT_OUTPUT);    /* 执行器未受理：硬故障 */
            latched = true;
            continue;
        }
        fault_count = 0;
    }
}

bool autopilot_task_init(void)
{
    static bool created = false;
    if (created) return true;
    if (xTaskCreateStatic(ap_control_task, "autopilot",
                          AP_CONTROL_TASK_STACK_WORDS, NULL,
                          AP_CONTROL_TASK_PRIORITY,
                          ap_stack, &ap_tcb) == NULL) {
        fail(SHIP_FAULT_INIT);
        return false;
    }
    created = true;
    return true;
}
