/* Control-owned board contract; only this interface belongs to the control module.
 * Base software must implement and validate every function outside autopilot/.
 * Register access, drivers, and board adaptation must not be added here. */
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
    uint32_t period_us;          /* task and sensor period, microseconds */
    uint32_t max_sensor_age_us;  /* oldest permitted measurement age, microseconds */
    uint32_t min_cycle_us;       /* earliest permitted cycle start, microseconds */
    uint32_t max_cycle_us;       /* latest permitted cycle start, microseconds */
} ship_config_t;

typedef struct {
    sensor_input_t sensor;
    double target_heading_deg;
    bool auto_requested;
    bool operator_authorized;
    bool steering_ready;
    /* Ages from reception timestamps on the same monotonic clock, in microseconds. */
    uint32_t heading_age_us, rate_age_us, rudder_age_us, speed_age_us;
} ship_input_t;

typedef enum {
    SHIP_FAULT_INIT, SHIP_FAULT_CONFIG, SHIP_FAULT_TIMING,
    SHIP_FAULT_INPUT, SHIP_FAULT_CONTROL, SHIP_FAULT_OUTPUT,
    SHIP_FAULT_SCHEDULER
} ship_fault_t;

/* Called once before configuration and control; true only when initialization
 * completes with output/authority inhibited and the monotonic clock running. */
bool ship_platform_init(void);
/* Called after successful init; true only for a complete, validated, vessel-specific
 * configuration issued by the control owner. Never substitute generic defaults. */
bool ship_platform_load_config(ship_config_t *config);
/* Monotonic modulo-2^32 microsecond counter shared by all reception timestamps.
 * Unsigned subtraction must be used for elapsed time and ages across wrap. */
uint32_t ship_platform_monotonic_us(void);
/* Nonblocking control-task snapshot; true only when all fields and ages form a
 * coherent, valid snapshot. false reports driver, communication, or validity errors. */
bool ship_platform_read(ship_input_t *input);
/* Startup/control-task context; assert external inhibit / transfer authority per
 * vessel-specific approved design. Idempotent and independent of RTOS availability.
 * Zero or last rudder angle must not be assumed safe. */
void ship_platform_inhibit(void);
/* Nonblocking control-task context; recheck interlocks and authority atomically
 * before forwarding rudder_deg (degrees). false means no verified acceptance;
 * the independent external safety path must remain effective. */
bool ship_platform_command(double rudder_deg);
/* Nonblocking startup/control-task alarm and telemetry; safe without the RTOS.
 * Logging must not delay control or serve as the only safety mechanism. */
void ship_platform_fault(ship_fault_t fault);
#endif
