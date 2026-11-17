/* STM32-friendly, fixed-step version of the default desktop step simulation.
 * This is a simulation, not an interface for controlling a real rudder. */
#ifndef AR_SIM_MAIN_STM32_H
#define AR_SIM_MAIN_STM32_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AR_STM32_SIM_PERIOD_MS 20U
#define AR_STM32_SIM_TOTAL_STEPS 6000U

typedef struct {
    uint32_t step;             /* zero-based step, state is after this step */
    double time_s;             /* step start time */
    double heading_deg;
    double heading_ref_deg;
    double rate_deg_s;
    double rudder_cmd_deg;
    double rudder_actual_deg;
} ar_stm32_sim_sample_t;

typedef enum {
    AR_STM32_SIM_RUNNING,
    AR_STM32_SIM_DONE,
    AR_STM32_SIM_ERROR
} ar_stm32_sim_status_t;

/* Call once before the first tick, or to restart. */
bool ar_stm32_sim_init(void);
/* Call once every 20 ms from a task/main loop. No delay or hardware I/O.
 * A non-NULL sample is written only when one step was successfully executed.
 * DONE is returned on the call after the final sample; ERROR is latched. */
ar_stm32_sim_status_t ar_stm32_sim_tick(ar_stm32_sim_sample_t *sample);

#ifdef __cplusplus
}
#endif
#endif
