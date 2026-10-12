/* Deterministic observations, independent of controller/plant tuning. */
#include "simulator.h"

int main(int argc, char** argv) {
    const char* kind = argc > 1 ? argv[1] : "positive";
    const double dt = 0.02;
    const double total = strcmp(kind, "crossings") == 0 ? 120.0 : 60.0;
    const double hold = strcmp(kind, "delayed") == 0 ? 20.0 : 10.0;
    const double step = strcmp(kind, "negative") == 0 ? -30.0 : 30.0;
    const double initial = strcmp(kind, "offset") == 0 ? 110.0
                         : strcmp(kind, "wrap") == 0 ? 170.0 : 0.0;
    int i, lastSign = 0, changes = 0;
    sim_result_t result;
    sim_result_init(&result);
    for (i = 0; i < (int)(total / dt); ++i) {
        sample_t row = {0};
        row.t = i * dt;
        row.psiRef = ar_normalize_angle_deg(initial + (row.t >= hold ? step : 0.0));
        row.psi = row.psiRef;
        if (row.t >= hold && row.t < hold + 2.0) row.psi -= step;
        else if (row.t >= hold + 2.0 && row.t < hold + 4.0) row.psi += step * 0.02;
        if (strcmp(kind, "unsettled") == 0 && row.t >= hold) row.psi -= step;
        row.psi = ar_normalize_angle_deg(row.psi);
        row.err = ar_angle_diff_deg(row.psiRef, row.psi);
        row.Kp = 1.0; row.Kd = 0.5;
        if (strcmp(kind, "crossings") == 0) {
            /* Thirteen sign changes, each with an intervening exact zero. */
            const int phase = i / 250;
            if (phase <= 13 && i % 250 != 0) row.rudderCmd = phase % 2 ? -0.1 : 0.1;
        }
        simulator_count_reversal(row.rudderCmd, &lastSign, &changes);
        if (!simulator_sample_push_(&result.samples, &result.samples_count,
                                     &result.samples_cap, &row)) return 3;
    }
    if (strcmp(kind, "nan") == 0) result.samples[1000].psi = NAN;
    if (strcmp(kind, "missing") == 0) result.samples_count--;
    simulator_compute_metrics(&result, step, hold, total, changes, NULL, 0);
    printf("%s %.17g %.17g %.17g %.17g %.17g\n", simulator_status_name(result.status),
           result.overshootPct, result.settlingTime, result.ess1Sigma,
           result.essBias, result.rudderFreq);
    if (argc > 2 && !simulator_export_csv(NULL, &result, argv[2])) return 3;
    sim_result_free(&result);
    return 0;
}
