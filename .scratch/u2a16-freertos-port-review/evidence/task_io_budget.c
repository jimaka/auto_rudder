#include <stdio.h>
#include <setjmp.h>
#include <string.h>
#include <stdlib.h>
#include "autopilot_task.c"
static jmp_buf done;
static unsigned frame, commands, faults;
static uint32_t sim_us, clock_calls, sample_us;
static int scenario;
static bool inhibited = true;
TickType_t xTaskGetTickCount(void) { return sim_us / 1000u; }
void vTaskDelayUntil(TickType_t *wake, TickType_t period) {
    if (frame) printf("end_frame=%u time=%u inhibit=%d commands=%u faults=%u\n", frame, sim_us, inhibited, commands, faults);
    if (++frame > 4u) longjmp(done,1);
    *wake += period;
    if (sim_us < *wake * 1000u) sim_us = *wake * 1000u;
    clock_calls = 0;
}
TaskHandle_t xTaskCreateStatic(void (*fn)(void *), const char *name, uint32_t depth, void *arg, unsigned priority, StackType_t *stack, StaticTask_t *tcb) {
    (void)fn; (void)name; (void)depth; (void)arg; (void)priority; (void)stack; return tcb;
}
bool ship_platform_init(void) { return true; }
bool ship_platform_load_config(ship_config_t *c) {
    c->pd=pd_controller_default_params(); c->gain_count=1;
    c->gains[0]=(gain_point_t){0.,100.,0,2.5,12.};
    c->period_us=20000; c->min_cycle_us=18000; c->max_cycle_us=24000;
    c->max_sensor_age_us=100000; return true;
}
uint32_t ship_platform_monotonic_us(void) {
    ++clock_calls;
    /* Second task clock read occurs after control calculation. Simulate 19 ms wall time. */
    if (frame==2u && clock_calls==2u) sim_us+=19000u;
    return sim_us;
}
bool ship_platform_read(ship_input_t *in) {
    memset(in,0,sizeof(*in));
    in->sensor=(sensor_input_t){0.,0.,0.,10.,0};
    in->target_heading_deg=10.; in->auto_requested=frame>=2;
    in->operator_authorized=true; in->steering_ready=true;
    in->heading_age_us=scenario==1 ? 99000u : 0u;
    sample_us=sim_us-in->heading_age_us;
    return true;
}
void ship_platform_inhibit(void) { inhibited=true; }
void ship_platform_fault(ship_fault_t f) { ++faults; printf("fault=%d at=%u\n",f,sim_us); }
bool ship_platform_command(double value) {
    if (scenario==0 && frame==2u) sim_us+=2000u;
    inhibited=false; ++commands;
    printf("ACCEPT frame=%u time=%u rudder=%.3f actual_heading_age=%u\n",frame,sim_us,value,sim_us-sample_us);
    return true;
}
int main(int argc,char **argv) {
    scenario=argc>1 ? atoi(argv[1]) : 0;
    if (!setjmp(done)) ap_control_task(NULL);
    printf("SUMMARY scenario=%d commands=%u faults=%u\n",scenario,commands,faults);
    return 0;
}
