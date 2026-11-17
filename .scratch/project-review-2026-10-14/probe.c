#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "autopilot_core.h"
#include "nomoto_plant.h"

static unsigned char storage[4096];
static bool read_blob(uint8_t *buf, size_t n, void *user) {
    (void)user; memcpy(buf, storage, n); return true;
}
int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "overflow") == 0) {
        maneuver_leg_t legs[32];
        printf("zigzag count=%zu\n", maneuver_sequencer_zigzag(legs, 32, 0, 10, 10, INT_MAX, false));
        return 0;
    }
    control_params_t bad = control_params_default_params(), loaded;
    bad.k = -1; bad.t = 8; bad.kp = 1; bad.kd = .5;
    control_params_update_crc(&bad);
    size_t off = control_params_serialize(&bad, storage, sizeof(storage));
    param_store_write_le_u32(storage, &off, bad.crc);
    param_store_t store;
    param_store_init(&store, read_blob, NULL, NULL, NULL);
    bool load_ok = param_store_load(&store, &loaded);
    printf("storage: loaded=%d range_valid=%d K=%g\n", load_ok, control_params_validate_range(&loaded), loaded.k);

    auto_tuner_t tuner;
    auto_tuner_init(&tuner);
    id_snapshot_t model = {true, true, .1, 20};
    auto_tuner_establish_baseline(&tuner, &model);
    tuner_input_t input = {0, 0, 0, 20, .02, 1, .4, {false, true, .5, 3}};
    gain_command_t g = auto_tuner_tick(&tuner, &input);
    printf("high_speed: enabled=%d gains=%g/%g valid=%d current_model_gate=%d\n", tuner.enabled_, g.Kp, g.Kd, g.valid,
        auto_tuner_stability_check(&tuner, .5, 3, g.Kp, g.Kd, 0));

    auto_tuner_params_t p = *auto_tuner_params(&tuner);
    p.escStep = -1;
    auto_tuner_set_params(&tuner, &p);
    input.speedKn = 5;
    g = auto_tuner_tick(&tuner, &input);
    printf("invalid_setter: stored_escStep=%g baseline=%d output_valid=%d freeze=%d\n", tuner.p_.escStep, tuner.baseline_established_, g.valid, tuner.freeze_reason_);

    maneuver_leg_t legs[32];
    size_t n = maneuver_sequencer_u_turn(legs, 32, 0, true, -25);
    maneuver_sequencer_t seq;
    maneuver_sequencer_init(&seq);
    maneuver_sequencer_set_legs(&seq, legs, n);
    for (int i = 0; i < 401; ++i) maneuver_sequencer_update(&seq, -i, -1, 1);
    printf("negative_u_turn: count=%zu rudder=%g threshold=%g after_400deg_index=%d done=%d\n", n, legs[0].target, legs[0].threshold, seq.idx, seq.done);
    n = maneuver_sequencer_williamson(legs, 32, 0, -25);
    printf("negative_williamson: count=%zu rudder=%g threshold=%g\n", n, legs[0].target, legs[0].threshold);

    auto_tuner_init(&tuner);
    model.K = .2; model.T = 8;
    auto_tuner_establish_baseline(&tuner, &model);
    input = (tuner_input_t){0, 0, 0, 5, .02, 1.6, 8.6, {false, true, .2, 8}};
    auto_tuner_tick(&tuner, &input);
    auto_tuner_suspend(&tuner);
    g = auto_tuner_tick(&tuner, &input);
    printf("suspend_then_tick: enabled=%d esc_active=%d\n", tuner.enabled_, tuner.esc_active_);

    printf("host_sizeof: tuner=%zu core=%zu diagnostic_buffers=%zu\n", sizeof(auto_tuner_t), sizeof(autopilot_core_t), 3*sizeof(auto_tuner_ring_buffer_t));
    for (int scenario = 0; scenario < 3; ++scenario) {
        const double ks[] = {.2, .5, .1}, ts[] = {8, 3, 20};
        autopilot_core_t ap;
        nomoto_plant_t plant;
        autopilot_core_init(&ap);
        nomoto_plant_init(&plant, ks[scenario], ts[scenario]);
        autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
        autopilot_core_set_heading_ref(&ap, 30);
        bool reported = false;
        int faults = 0;
        double max_heading = 0;
        for (int i = 0; i < 6000; ++i) {
            sensor_input_t s = {plant.psi_, plant.r_, plant.delta_act_, 8, 0};
            autopilot_output_t out = autopilot_core_step_checked(&ap, &s, .02);
            faults += out.status != AP_CONTROL_OK;
            if (ap.tuner_.baseline_established_ && !reported) {
                printf("cold_start_first_baseline: true_K/T=%g/%g time=%g estimated_K/T=%g/%g\n",
                    ks[scenario], ts[scenario], i*.02, ap.tuner_.base_k_, ap.tuner_.base_t_);
                reported = true;
            }
            nomoto_plant_step(&plant, out.rudderCmdDeg, .02);
            if (plant.psi_ > max_heading) max_heading = plant.psi_;
        }
        printf("cold_start_final: true_K/T=%g/%g faults=%d heading=%g peak=%g\n", ks[scenario], ts[scenario], faults, plant.psi_, max_heading);
    }
    return 0;
}
