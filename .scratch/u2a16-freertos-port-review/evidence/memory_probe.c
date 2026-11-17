#include <stdio.h>
#include <string.h>
#include <stddef.h>
static size_t cleared_bytes, clear_calls;
static void *tracked_memset(void *p, int c, size_t n) {
    cleared_bytes += n; ++clear_calls; return memset(p,c,n);
}
#define memset tracked_memset
#include "autopilot_core.h"
#undef memset
static autopilot_core_t core;
static void log_clear(const char *stage) {
    printf("%s memset_calls=%zu cleared_bytes=%zu\n",stage,clear_calls,cleared_bytes);
    clear_calls=cleared_bytes=0;
}
int main(void) {
    printf("core=%zu tuner=%zu rings=%zu array_payload=%zu\n",sizeof(core),sizeof(core.tuner_),3*sizeof(auto_tuner_ring_buffer_t),3*sizeof(core.tuner_.window_err_.buf_));
    autopilot_core_init(&core); log_clear("core_init");
    auto_tuner_params_t p=*auto_tuner_params(&core.tuner_);
    p.highSpeedDeactivateKn=-1.0;
    autopilot_core_set_tuner_params(&core,&p); log_clear("disable_tuner");
    autopilot_core_set_mode(&core,AP_MODE_AUTO_HEADING); log_clear("manual_to_auto");
    autopilot_core_set_mode(&core,AP_MODE_MANUAL); log_clear("auto_to_manual");
    return 0;
}
