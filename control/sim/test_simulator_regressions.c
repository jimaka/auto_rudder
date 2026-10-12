/* simulator.h 回归测试（对应 simulator.h 排查报告发现 1~4 及 set_table 返回值被忽略）：
 *   case 1: 各 runner 入口复位辨识器——复用 simulator_t 换船后，基线只能在重新辨识
 *           收敛后建立（未复位时旧船模型 t≈1s 即时接管且结论翻转为 FAIL）；
 *   case 2: metrics/采样 err 用最短角差——stepDeg=-180 正常评估（修复前恒 INVALID），
 *           稳态窗内跨 ±180° 的样本不再打爆调节时间与稳态统计；
 *   case 3: run_maneuver/run_ident_trial 与其他 runner 一样拒绝非法运行参数
 *           （不执行、无采样；修复前存在 float-cast-overflow / 除零 UB）；
 *   case 4: 空机动序列不得 vacuously completed=true；
 *   case 5: 调度表拒绝非法增益（Kd<0）时 runner 失败可见，不静默沿用旧表执行。
 * 全部断言通过返回 0；任一失败打印 FAIL 行并返回 1。 */
#include "simulator.h"

static int failures = 0;

static void check(const char* name, int ok) {
    if (ok) { printf("ok   %s\n", name); return; }
    printf("FAIL %s\n", name);
    ++failures;
}

static void test_runner_resets_identifier(void) {
    simulator_t sim;
    simulator_init(&sim);
    /* 第一场 tune：让辨识器收敛到旧船 K=0.2/T=8 的模型 */
    tune_result_t t1 = simulator_run_tune_convergence(&sim, 0.2, 8.0, 10.0, 1200.0, 0.0);
    const int converged = t1.identValid && fabs(t1.Khat - 0.2) / 0.2 <= 0.25;
    tune_result_free(&t1);
    check("case1 首场 tune 辨识收敛（前置条件）", converged);

    /* 同一 simulator_t 换船 K=0.5/T=3 跑 esc：复位后与全新对照一致
     * （全新：基线 t≈31s，PASS；未复位：旧模型 t≈1s 接管，FAIL） */
    esc_result_t e1 = simulator_run_esc(&sim, 0.5, 3.0, 10.0, 480.0, 0.0);
    check("case1 复用 simulator 换船后基线按新船辨识建立（>=10s）",
          e1.baselineEstablished && e1.baselineSec >= 10.0);
    check("case1 复用 simulator 换船后 esc 结论 PASS（与全新一致）", e1.status == SIM_PASS);
    simulator_free(&sim);

    simulator_t fresh;
    simulator_init(&fresh);
    esc_result_t e2 = simulator_run_esc(&fresh, 0.5, 3.0, 10.0, 480.0, 0.0);
    check("case1 全新 simulator esc K=0.5/T=3 PASS（对照）", e2.status == SIM_PASS);
    simulator_free(&fresh);
}

static void test_err_angle_wrap(void) {
    simulator_t s;
    simulator_init(&s);
    sim_result_t rp = simulator_run_step(&s, 10.0, 1, 180.0, 10.0, 120.0);
    check("case2 run_step stepDeg=+180 正常评估", rp.status != SIM_INVALID);
    sim_result_free(&rp);
    simulator_free(&s);

    simulator_t s2;
    simulator_init(&s2);
    sim_result_t rn = simulator_run_step(&s2, 10.0, 1, -180.0, 10.0, 120.0);
    check("case2 run_step stepDeg=-180 不再恒 INVALID", rn.status != SIM_INVALID);
    int bounded = rn.samples_count > 0;
    for (size_t i = 0; i < rn.samples_count; ++i)
        bounded = bounded && rn.samples[i].err > -180.0 && rn.samples[i].err <= 180.0;
    check("case2 stepDeg=-180 全程 err 为最短角差（(-180,180] 内，修复前末拍为 -359.83）",
          bounded);
    sim_result_free(&rn);
    simulator_free(&s2);

    /* metrics 侧：120s、10s 处 +178° 阶跃、20s 线性到达；稳态窗内塞入一拍
     * psi=-179.5°（nomoto_plant 归一化输出形态，物理误差仅 2.5°） */
    enum { N = 6000 };
    static sample_t buf[N];
    sim_result_t r;
    sim_result_init(&r);
    for (int k = 0; k < N; ++k) {
        const double t = k * 0.02;
        double psi = 0.0;
        sample_t* row = &buf[k];
        if (t >= 10.0) {
            const double x = (t - 10.0) / 20.0;
            psi = x >= 1.0 ? 178.0 : 178.0 * x;
        }
        if (k == 5500) psi = -179.5;  /* t=110s，稳态窗（最后 20s）内 */
        memset(row, 0, sizeof *row);
        row->t = t;
        row->psi = psi;
        row->psiRef = t >= 10.0 ? 178.0 : 0.0;
        row->err = ar_angle_diff_deg(row->psiRef, psi);
        row->Kp = 2.5; row->Kd = 8.6; row->mode = 1;
    }
    r.samples = buf; r.samples_count = N; r.samples_cap = N;
    simulator_compute_metrics(&r, 178.0, 10.0, 120.0, 2, NULL, 0);
    check("case2 metrics 稳态回绕样本按最短角差评估 PASS", r.status == SIM_PASS);
    check("case2 metrics 稳态回绕样本调节时间不被打爆",
          isfinite(r.settlingTime) && r.settlingTime <= 30.0);
}

static void test_maneuver_trial_param_validation(void) {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS,
                                               0.0, 10.0, 15.0, 3, false);

    simulator_t s1;
    simulator_init(&s1);
    maneuver_result_t r1 = simulator_run_maneuver(&s1, legs, n, 0.2, 8.0, 200.0, 0, 5.0);
    check("case3 run_maneuver 拒绝 speed=200 且不执行（修复前执行 250 拍）",
          !r1.completed && s1.lastSamplesCount == 0);
    simulator_free(&s1);

    /* seconds=2e10：拍数 1e12 超 int，修复前 float-cast-overflow UB */
    simulator_t s2;
    simulator_init(&s2);
    maneuver_result_t r2 = simulator_run_maneuver(&s2, legs, n, 0.2, 8.0, 10.0, 0, 2e10);
    check("case3 run_maneuver 拒绝 seconds=2e10", !r2.completed && s2.lastSamplesCount == 0);
    trial_result_t t2 = simulator_run_ident_trial(&s2, 0.2, 8.0, 10.0, 2e10, 20.0, 20.0, 4);
    check("case3 run_ident_trial 拒绝 maxSec=2e10",
          !t2.applied && t2.trialSec == 0.0 && s2.lastSamplesCount == 0);
    simulator_free(&s2);

    /* recordEvery=0：修复前 k % 0 除零 UB */
    simulator_t s3;
    simulator_init(&s3);
    s3.recordEvery = 0;
    maneuver_result_t r3 = simulator_run_maneuver(&s3, legs, n, 0.2, 8.0, 10.0, 0, 5.0);
    check("case3 run_maneuver 拒绝 recordEvery=0", !r3.completed && s3.lastSamplesCount == 0);
    trial_result_t t3 = simulator_run_ident_trial(&s3, 0.2, 8.0, 10.0, 300.0, 20.0, 20.0, 4);
    check("case3 run_ident_trial 拒绝 recordEvery=0",
          !t3.applied && t3.trialSec == 0.0 && s3.lastSamplesCount == 0);
    simulator_free(&s3);
}

static void test_empty_maneuver_not_completed(void) {
    simulator_t s;
    simulator_init(&s);
    maneuver_result_t r = simulator_run_maneuver(&s, NULL, 0, 0.2, 8.0, 10.0, 0, 300.0);
    check("case4 空机动序列 completed=false（修复前 vacuously true）",
          !r.completed && !r.seqDone && s.lastSamplesCount == 0);
    simulator_free(&s);
}

static void test_gain_table_rejection_visible(void) {
    simulator_t s;
    simulator_init(&s);
    const gain_point_t known[] = {{0.0, 100.0, 0, 1.5, 0.6}};
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS,
                                               0.0, 10.0, 15.0, 3, false);
    check("case5 安装已知调度表（前置）",
          gain_schedule_set_table(autopilot_core_schedule_mut(&s.ap), known, 1));
    /* K=0.2,T=1.0 → 内联极点配置 Kd=(2*0.85*0.25*1-1)/0.2=-2.875<0：
     * 修复前 set_table 失败被忽略，仿真静默用旧表执行 */
    maneuver_result_t r = simulator_run_maneuver(&s, legs, n, 0.2, 1.0, 10.0, 0, 5.0);
    check("case5 Kd<0 时 run_maneuver 拒绝执行（不静默沿用旧表）",
          !r.completed && s.lastSamplesCount == 0);
    check("case5 非法增益表被拒后旧表保持原样",
          gain_schedule_table_count(autopilot_core_schedule_mut(&s.ap)) == 1);
    simulator_free(&s);

    /* 对照：合法参数安装极点配置表并真实执行 */
    simulator_t ok;
    simulator_init(&ok);
    maneuver_result_t ro = simulator_run_maneuver(&ok, legs, n, 0.2, 8.0, 10.0, 0, 120.0);
    check("case5 合法机动安装 4 行极点配置表并执行",
          gain_schedule_table_count(autopilot_core_schedule_mut(&ok.ap)) == 4
          && ok.lastSamplesCount > 0);
    (void)ro;
    simulator_free(&ok);
}

int main(void) {
    test_runner_resets_identifier();
    test_err_angle_wrap();
    test_maneuver_trial_param_validation();
    test_empty_maneuver_not_completed();
    test_gain_table_rejection_visible();
    if (failures) { printf("%d 项断言失败\n", failures); return 1; }
    printf("全部断言通过\n");
    return 0;
}
