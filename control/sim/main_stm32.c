/*
 * STM32 integration for main.c's default step_typical Nomoto simulation.
 *
 * Add this file to the CubeIDE project, add control/include and control/sim
 * to include paths, and link the C math library if required. Call init once,
 * then call tick at 50 Hz from the main loop/task using a hardware timer.
 * Process samples outside interrupt context. There is no HAL dependency,
 * main(), CLI, heap-backed trace, printf, file I/O, or hardware rudder output.
 *
 * This runs a simulated plant; it is not production autopilot firmware.
 * The caller must handle missed timer ticks and validate timing and resources
 * on the selected MCU. The API is single-instance and not thread-safe.
 *
 * CubeMX integration sketch (run in the main loop/task, not the timer ISR):
 *   ar_stm32_sim_sample_t sample;
 *   if (!ar_stm32_sim_init()) { ... handle initialization failure ... }
 *   // Whenever the 20 ms timer signals one tick:
 *   ar_stm32_sim_status_t status = ar_stm32_sim_tick(&sample);
 *   // RUNNING: consume sample; DONE: stop; ERROR: report failure.
 * Timer setup, tick counting, concurrency and output belong to the board app.
 */
#include "main_stm32.h"

#include <autopilot_core.h>
#include <math.h>

#include "nomoto_plant.h"

#define SIM_DT_SECONDS 0.02
#define SIM_HOLD_STEPS 500U
#define SIM_STEP_DEG 30.0
#define SIM_SPEED_KN 10.0
#define SIM_SEA_STATE 1

static autopilot_core_t sim_ap;
static nomoto_plant_t sim_plant;
static uint32_t sim_step;
static bool sim_ready;
static bool sim_error;

bool ar_stm32_sim_init(void) {
  const double k = 0.2, t = 8.0, zeta = 0.85, wn = 0.25;
  const double kp = wn * wn * t / k;
  const double kd = (2.0 * zeta * wn * t - 1.0) / k;
  const gain_point_t gains[] = {{0.0, 100.0, 0, kp, kd},
                                {0.0, 100.0, 1, kp, kd},
                                {0.0, 100.0, 2, kp, kd},
                                {0.0, 100.0, 3, kp, kd}};
  auto_tuner_params_t tuner;

  sim_ready = false;
  sim_error = false;
  sim_step = 0;
  nomoto_plant_init(&sim_plant, k, t);
  autopilot_core_init(&sim_ap);
  autopilot_core_set_mode(&sim_ap, AP_MODE_AUTO_HEADING);
  autopilot_core_set_heading_ref(&sim_ap, 0.0);
  if (!gain_schedule_set_table(autopilot_core_schedule_mut(&sim_ap), gains,
                               4)) {
    sim_error = true;
    return false;
  }
  tuner = *auto_tuner_params(autopilot_core_tuner(&sim_ap));
  tuner.highSpeedDeactivateKn = -1.0;
  autopilot_core_set_tuner_params(&sim_ap, &tuner);
  sim_ready = true;
  print(
      "STM32 sim init: k=%.3f, t=%.3f, zeta=%.3f, wn=%.3f, kp=%.3f, kd=%.3f\n",
      k, t, zeta, wn, kp, kd);
  return true;
}

ar_stm32_sim_status_t ar_stm32_sim_tick(ar_stm32_sim_sample_t* sample) {
  sensor_input_t sensor;
  autopilot_output_t output;
  double reference;

  if (!sim_ready || sim_error) return AR_STM32_SIM_ERROR;
  if (sim_step >= AR_STM32_SIM_TOTAL_STEPS) return AR_STM32_SIM_DONE;
  if (sim_step == SIM_HOLD_STEPS)
    autopilot_core_set_heading_ref(&sim_ap, SIM_STEP_DEG);
  reference = sim_step >= SIM_HOLD_STEPS ? SIM_STEP_DEG : 0.0;

  sensor.headingDeg = sim_plant.psi_;
  sensor.rateDegS = sim_plant.r_;
  sensor.rudderDeg = sim_plant.delta_act_;
  sensor.speedKn = SIM_SPEED_KN;
  sensor.seaState = SIM_SEA_STATE;
  output = autopilot_core_step_checked(&sim_ap, &sensor, SIM_DT_SECONDS);
  if (!output.valid || output.status != AP_CONTROL_OK ||
      !isfinite(output.rudderCmdDeg)) {
    sim_error = true;
    return AR_STM32_SIM_ERROR;
  }
  nomoto_plant_step(&sim_plant, output.rudderCmdDeg, SIM_DT_SECONDS);
  if (!isfinite(sim_plant.psi_) || !isfinite(sim_plant.r_) ||
      !isfinite(sim_plant.delta_act_)) {
    sim_error = true;
    return AR_STM32_SIM_ERROR;
  }
  if (sample != NULL) {
    sample->step = sim_step;
    sample->time_s = sim_step * SIM_DT_SECONDS;
    sample->heading_deg = sim_plant.psi_;
    sample->heading_ref_deg = reference;
    sample->rate_deg_s = sim_plant.r_;
    sample->rudder_cmd_deg = output.rudderCmdDeg;
    sample->rudder_actual_deg = sim_plant.delta_act_;
  }
  ++sim_step;
  return AR_STM32_SIM_RUNNING;
}
