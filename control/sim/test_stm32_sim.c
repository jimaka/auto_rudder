#include "main_stm32.h"
#include "simulator.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    simulator_t sim;
    ar_stm32_sim_sample_t sample;
    size_t i;
    if (ar_stm32_sim_tick(&sample) != AR_STM32_SIM_ERROR || !ar_stm32_sim_init()) return 1;
    simulator_init(&sim);
    sim_result_t result = simulator_run_step(&sim, 10.0, 1, 30.0, 10.0, 120.0);
    if (result.samples_count != AR_STM32_SIM_TOTAL_STEPS) return 2;
    for (i = 0; i < result.samples_count; i++) {
        const sample_t *ref = &result.samples[i];
        if (ar_stm32_sim_tick(&sample) != AR_STM32_SIM_RUNNING || sample.step != i ||
            fabs(sample.heading_deg-ref->psi) > 1e-10 ||
            fabs(sample.rate_deg_s-ref->rate) > 1e-10 ||
            fabs(sample.rudder_cmd_deg-ref->rudderCmd) > 1e-10 ||
            fabs(sample.rudder_actual_deg-ref->rudderAct) > 1e-10 ||
            fabs(sample.heading_ref_deg-ref->psiRef) > 1e-10) {
            fprintf(stderr, "Mismatch at step %zu\n", i); return 3;
        }
    }
    if (ar_stm32_sim_tick(&sample) != AR_STM32_SIM_DONE || !ar_stm32_sim_init() ||
        ar_stm32_sim_tick(&sample) != AR_STM32_SIM_RUNNING || sample.step != 0) return 4;
    sim_result_free(&result);
    simulator_free(&sim);
    puts("6000 steps match desktop simulation; done and restart passed");
    return 0;
}
