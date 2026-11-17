/*
 * Board-side batch runner for the desktop simulator's built-in cases.
 * SIMULATION ONLY: does not read sensors or control a real rudder.
 *
 * STM32 build: define AR_SIM_STM32 and add this file (NOT sim/main.c or
 * embedded/main.c) as the only main. Include the project's CubeMX main.h,
 * FreeRTOS headers, control/include and control/sim. Provide the usual STM32
 * startup and FreeRTOS port. HAL_Init runs with the board's reset clock; adapt
 * startup/clock configuration to the selected board. Do not combine competing
 * FreeRTOS and HAL SysTick handlers. Output is nonblocking SWO ITM port 0;
 * enable SWO/ITM in the debugger and configure the correct SWO clock. If the
 * debugger is absent or busy, characters are dropped, never buffered.
 *
 * The existing desktop runners store traces with malloc/realloc and need a
 * large C-library heap (several MB may be needed) AND a large FreeRTOS task
 * stack. Configure/measure both on the target; FreeRTOS heap and the C heap
 * are normally separate. This is NOT suitable for small-RAM MCUs as written.
 * Runners execute as fast as possible, not wall-clock 50 Hz. Validation
 * timing numbers are not trustworthy without a target clock() implementation
 * and are affected by logging. Enable newlib printf float support if needed.
 *
 * Host build for verification: cc -std=c99 -Icontrol/include -Icontrol/sim
 * control/sim/main_stm32_all.c -lm -o /tmp/ar_board_suite
 */
#include <autopilot_core.h>
#include <stdint.h>
#include <stdio.h>

static void board_sim_observer(autopilot_core_t *ap, const sensor_input_t *sensor,
                               double dt, const autopilot_output_t *out);
static unsigned board_allocation_failed;
#define AR_SIM_STEP_OBSERVER(ap, sensor, dt, out) board_sim_observer(ap, sensor, dt, out)
#define AR_SIM_ALLOCATION_FAILURE() (board_allocation_failed = 1U)
#define main ar_desktop_sim_main
#include "main.c"
#undef main

static unsigned long board_sim_tick;
static const char *board_sim_case;

static void board_sim_observer(autopilot_core_t *ap, const sensor_input_t *sensor,
                               double dt, const autopilot_output_t *out) {
    (void)dt;
    /* The desktop cases all use dt=0.02 s: report once per simulated second. */
    if ((board_sim_tick++ % 50UL) == 0UL) {
        printf("TRACE case=%s step=%lu mode=%d valid=%d status=%d ident=%d baseline=%d "
               "heading=%.2f rudder_cmd=%.2f rudder_actual=%.2f\n",
               board_sim_case, board_sim_tick - 1UL, (int)autopilot_core_mode(ap),
               (int)out->valid, (int)out->status,
               (int)nomoto_identifier_valid(autopilot_core_identifier(ap)),
               (int)auto_tuner_baseline_established(autopilot_core_tuner(ap)), sensor->headingDeg,
               out->rudderCmdDeg, sensor->rudderDeg);
    }
}

typedef struct { const char *name; int argc; char *argv[5]; } board_case_t;

/* All built-in CLI modes, using each desktop mode's default settings. The MMG
 * trial/ESC/tune combinations are explicitly rejected by the desktop runner. */
static const board_case_t board_cases[] = {
    {"nomoto_all", 2, {"ar_sim", "--all"}},
    {"mmg_all", 4, {"ar_sim", "--all", "--plant", "mmg"}},
    {"nomoto_ident", 2, {"ar_sim", "--ident"}},
    {"mmg_ident", 4, {"ar_sim", "--ident", "--plant", "mmg"}},
    {"nomoto_trial", 2, {"ar_sim", "--trial"}},
    {"nomoto_esc", 2, {"ar_sim", "--esc"}},
    {"nomoto_tune", 2, {"ar_sim", "--tune"}},
    {"nomoto_validate", 2, {"ar_sim", "--validate"}},
    {"mmg_validate", 4, {"ar_sim", "--validate", "--plant", "mmg"}},
#define MANEUVER_CASES(name) \
    {"nomoto_" name, 3, {"ar_sim", "--maneuver", name}}, \
    {"mmg_" name, 5, {"ar_sim", "--maneuver", name, "--plant", "mmg"}}
    MANEUVER_CASES("williamson"),
    MANEUVER_CASES("uturn"),
    MANEUVER_CASES("zigzag"),
    MANEUVER_CASES("circles"),
    MANEUVER_CASES("cloverleaf"),
    MANEUVER_CASES("search")
#undef MANEUVER_CASES
};

static int board_sim_run_all(void) {
    unsigned failures = 0;
    size_t i;
    setvbuf(stdout, NULL, _IONBF, 0);
    for (i = 0; i < sizeof(board_cases) / sizeof(board_cases[0]); ++i) {
        char *argv[6] = {0};
        int j, rc;
        board_sim_case = board_cases[i].name;
        board_sim_tick = 0;
        board_allocation_failed = 0;
        for (j = 0; j < board_cases[i].argc; ++j) argv[j] = board_cases[i].argv[j];
        printf("CASE_BEGIN %s\n", board_sim_case);
        rc = ar_desktop_sim_main(board_cases[i].argc, argv);
        if (board_allocation_failed) {
            printf("CASE_INVALID %s allocation_failed=1\n", board_sim_case);
            rc = 2;
        }
        printf("CASE_END %s rc=%d controller_steps=%lu\n", board_sim_case, rc, board_sim_tick);
        if (rc != 0) ++failures;
    }
    printf("SUITE_END cases=%u nonzero=%u\n",
           (unsigned)(sizeof(board_cases) / sizeof(board_cases[0])), failures);
    return failures ? 1 : 0;
}

#ifdef AR_SIM_STM32
#include "main.h" /* CubeMX HAL and CMSIS definitions for the selected chip */
#include "FreeRTOS.h"
#include "task.h"
#ifndef AR_SIM_TASK_STACK_WORDS
#define AR_SIM_TASK_STACK_WORDS 32768U /* placeholder; target measurement required */
#endif
#ifndef AR_SIM_TASK_PRIORITY
#define AR_SIM_TASK_PRIORITY (tskIDLE_PRIORITY + 1U)
#endif

/* newlib output via debugger's ITM port 0; intentionally drop when not ready. */
int _write(int fd, char *buf, int len) {
    int i;
    (void)fd;
    for (i = 0; i < len; ++i) {
        unsigned retries = 5000U;
        if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) ||
            !(ITM->TCR & ITM_TCR_ITMENA_Msk) || !(ITM->TER & 1UL)) continue;
        while (ITM->PORT[0].u32 == 0UL && retries > 0U) --retries;
        if (retries > 0U) ITM->PORT[0].u8 = (uint8_t)buf[i];
    }
    return len;
}

static void board_sim_task(void *arg) {
    (void)arg;
    (void)board_sim_run_all();
    vTaskDelete(NULL);
}

int main(void) {
    HAL_Init();
    /* Implement board clock setup here if required for the FreeRTOS port. */
    if (xTaskCreate(board_sim_task, "sim_suite", AR_SIM_TASK_STACK_WORDS,
                    NULL, AR_SIM_TASK_PRIORITY, NULL) == pdPASS)
        vTaskStartScheduler();
    /* Task allocation or scheduler failure; use a debugger to inspect here. */
    for (;;) { }
}
#else
int main(void) { return board_sim_run_all(); }
#endif
