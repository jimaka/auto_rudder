/* Board-specific contract for the ship control integration skeleton.
 * No implementation is supplied: the project must provide and validate it. */
#ifndef AR_SHIP_PLATFORM_H
#define AR_SHIP_PLATFORM_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <autopilot_core.h>

typedef struct {
    pd_controller_params_t pd;
    gain_point_t gains[GAIN_SCHEDULE_MAX_POINTS];
    size_t gain_count;
    uint32_t period_us;          /* validated task and sensor period */
    uint32_t max_sensor_age_us;  /* oldest permitted age for each measurement */
    uint32_t min_cycle_us;       /* earliest permitted cycle start */
    uint32_t max_cycle_us;       /* latest permitted cycle start, > period_us */
} ship_config_t;

typedef struct {
    sensor_input_t sensor;
    double target_heading_deg;
    bool auto_requested;
    bool operator_authorized;
    bool steering_ready;
    /* Ages calculated by the driver from monotonic reception timestamps. */
    uint32_t heading_age_us, rate_age_us, rudder_age_us, speed_age_us;
} ship_input_t;

typedef enum {
    SHIP_FAULT_INIT, SHIP_FAULT_CONFIG, SHIP_FAULT_TIMING,
    SHIP_FAULT_INPUT, SHIP_FAULT_CONTROL, SHIP_FAULT_OUTPUT,
    SHIP_FAULT_SCHEDULER
} ship_fault_t;

/* Must boot with output/authority inhibited; init peripherals and monotonic clock. */
bool ship_platform_init(void);
/* Must return independently validated vessel-specific configuration, never defaults. */
bool ship_platform_load_config(ship_config_t *config);
/* Monotonic modulo-2^32 microsecond counter; valid across wrap for short intervals. */
uint32_t ship_platform_monotonic_us(void);
/* Atomic, coherent snapshot; false on driver, communication, or authorization errors. */
bool ship_platform_read(ship_input_t *input);
/* Assert external inhibit / transfer authority per vessel-specific approved design.
 * Must be idempotent; must not imply that zero or last rudder angle is safe. */
void ship_platform_inhibit(void);
/* Must recheck interlocks and authority atomically before forwarding the command.
 * false means no verified acceptance; external safety path must act independently. */
bool ship_platform_command(double rudder_deg);
/* Nonblocking alarm/telemetry; must not be the only safety mechanism. */
void ship_platform_fault(ship_fault_t fault);
#endif
