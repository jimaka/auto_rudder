#include <stdio.h>
#include <setjmp.h>
#include <string.h>
#include <stdlib.h>
#include "autopilot_task.c"
static jmp_buf end_test;
static unsigned frame, commands, inhibits, faults;
static bool inhibited = true;
static int bad_count, scenario;
TickType_t xTaskGetTickCount(void) { return frame * 20u; }
void vTaskDelayUntil(TickType_t *wake, TickType_t period) {
    if (frame) printf("frame=%u inhibit=%d commands=%u faults=%u core_recovery=%d\n",
        frame, inhibited, commands, faults, ap.recovery_pending_);
    if (++frame > (unsigned)(bad_count + 3)) longjmp(end_test, 1);
    *wake += period;
}
TaskHandle_t xTaskCreateStatic(void (*fn)(void *), const char *name,
        uint32_t depth, void *arg, unsigned priority, StackType_t *stack,
        StaticTask_t *tcb) {
    (void)fn; (void)name; (void)depth; (void)arg; (void)priority; (void)stack;
    return tcb;
}
bool ship_platform_init(void) { return true; }
bool ship_platform_load_config(ship_config_t *c) {
    c->pd = pd_controller_default_params(); c->pd.quant = 0.2; c->gain_count = 1;
    c->gains[0] = (gain_point_t){0., 100., 0, 2.5, 12.};
    c->period_us=20000; c->min_cycle_us=18000; c->max_cycle_us=24000;
    c->max_sensor_age_us=100000; return true;
}
uint32_t ship_platform_monotonic_us(void) { return frame * 20000u - (frame >= 3 ? 1000u : 0u); }
bool ship_platform_read(ship_input_t *in) {
    const bool bad = frame >= 3 && frame < (unsigned)(3 + bad_count);
    memset(in, 0, sizeof(*in));
    in->sensor = (sensor_input_t){0., 0., 0., 10., 0};
    in->target_heading_deg=10.; in->auto_requested=frame>=2;
    in->operator_authorized=!(scenario==0 && bad); in->steering_ready=true;
    if (scenario==1 && bad) return false;
    if (scenario==2 && bad) in->sensor.headingDeg=NAN;
    return true;
}
void ship_platform_inhibit(void) { inhibited=true; ++inhibits; }
void ship_platform_fault(ship_fault_t f) { printf("fault=%d frame=%u core_status=%d pd_status=%d dt=%.3f\n", (int)f,frame,(int)ap.status_,(int)ap.pd_.status_,ap.pd_.p_.dt); ++faults; }
bool ship_platform_command(double value) {
    if (!isfinite(value)) abort();
    inhibited=false; ++commands; return true;
}
int main(int argc,char **argv) {
    bad_count=argc>1 ? atoi(argv[1]) : 2; scenario=argc>2 ? atoi(argv[2]) : 0;
    if (!setjmp(end_test)) ap_control_task(NULL);
    printf("summary bad_frames=%d scenario=%d commands=%u inhibits=%u faults=%u\n",
           bad_count,scenario,commands,inhibits,faults);
    return 0;
}
