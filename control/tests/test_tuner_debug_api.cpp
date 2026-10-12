// test_tuner_debug_api.cpp
// 实船调试接口（tuner_debug_api.h）单元测试：
//   每个功能可单独调用、行为与 AutoTuner 在线路径一致、force_* 系列确属旁路。
// C 移植：被测对象改为 C 接口（tuner_debug_api.h / auto_tuner.h），断言数值不变。
#include "tuner_debug_api.h"
#include <gtest/gtest.h>
#include <cmath>

namespace {

// 典型船参数（与 test_auto_tuner.cpp 惯例一致）
constexpr double K_SHIP = 0.2;
constexpr double T_SHIP = 8.0;

TEST(TunerDebugApi, PolePlacementPassThrough) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    double kp1, kd1, kp2, kd2;
    EXPECT_TRUE(tuner_debug_api_pole_placement(&api, K_SHIP, T_SHIP, 0.85, 0.20, &kp1, &kd1));
    EXPECT_TRUE(auto_tuner_pole_placement(K_SHIP, T_SHIP, 0.85, 0.20, &kp2, &kd2));
    EXPECT_DOUBLE_EQ(kp1, kp2);
    EXPECT_DOUBLE_EQ(kd1, kd2);
    // 退化输入同样拒绝
    EXPECT_FALSE(tuner_debug_api_pole_placement(&api, 0.0, T_SHIP, 0.85, 0.20, &kp1, &kd1));
}

TEST(TunerDebugApi, StabilityCheckPassThrough) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    double kp, kd;
    ASSERT_TRUE(auto_tuner_pole_placement(K_SHIP, T_SHIP, 0.85, 0.20, &kp, &kd));
    EXPECT_TRUE(tuner_debug_api_stability_check(&api, K_SHIP, T_SHIP, kp, kd, 0.0));
    // 逐条违反：高振荡 / 高带宽（Kp 拉大）/ 负 Kp
    EXPECT_FALSE(tuner_debug_api_stability_check(&api, K_SHIP, T_SHIP, kp, kd, 99.0));
    EXPECT_FALSE(tuner_debug_api_stability_check(&api, K_SHIP, T_SHIP, kp * 100.0, kd, 0.0));
    EXPECT_FALSE(tuner_debug_api_stability_check(&api, K_SHIP, T_SHIP, -kp, kd, 0.0));
}

TEST(TunerDebugApi, EstablishBaselineThenSnapshotConsistent) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    double kpExp, kdExp;
    ASSERT_TRUE(auto_tuner_pole_placement(K_SHIP, T_SHIP, 0.85, 0.20, &kpExp, &kdExp));
    const tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_TRUE(s.baselineEstablished);
    EXPECT_DOUBLE_EQ(s.curKp, kpExp);
    EXPECT_DOUBLE_EQ(s.curKd, kdExp);
    EXPECT_DOUBLE_EQ(s.baselineKp, kpExp);
    EXPECT_DOUBLE_EQ(s.baseK, K_SHIP);
    EXPECT_DOUBLE_EQ(s.baseT, T_SHIP);
}

TEST(TunerDebugApi, EvaluateEstimateDriftGateSemantics) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    // 漂移在 25% 阈值内：driftGate=true 拒绝（ESC 自治）
    EXPECT_FALSE(tuner_debug_api_evaluate_estimate(&api, K_SHIP * 1.10, T_SHIP * 1.10, 0.0,
                                                   /*driftGate=*/true, /*forceRebase=*/false));
    // 漂移超阈值：接受并重基线
    EXPECT_TRUE(tuner_debug_api_evaluate_estimate(&api, K_SHIP * 1.40, T_SHIP * 1.40, 0.0,
                                                  /*driftGate=*/true, /*forceRebase=*/false));
    const tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_DOUBLE_EQ(s.baseK, K_SHIP * 1.40);
}

TEST(TunerDebugApi, ConstSnapshotPreservesCostGradientAndWindowState) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    tuner_debug_api_force_gradient(&api, 1e-9, -2e-9);
    for (int i = 0; i < 10; ++i) tuner_debug_api_accumulate_once(&api, 1.0, 2.0, true);
    const double cost = tuner_debug_api_current_j(&api);
    ASSERT_GT(cost, 0.0);
    const auto_tuner_t* view = &t;
    const tuner_debug_snapshot_t first = tuner_debug_api_snapshot_of(view);
    const tuner_debug_snapshot_t second = tuner_debug_api_snapshot_of(view);
    EXPECT_TRUE(first.baselineEstablished);
    EXPECT_TRUE(first.enabled);
    EXPECT_DOUBLE_EQ(first.gradKp, 1e-9);
    EXPECT_DOUBLE_EQ(first.gradKd, -2e-9);
    EXPECT_EQ(first.windowSamples, 10u);
    EXPECT_EQ(first.demodCount, 10u);
    EXPECT_EQ(second.windowSamples, first.windowSamples);
    EXPECT_EQ(second.demodCount, first.demodCount);
    EXPECT_DOUBLE_EQ(second.demodKpSum, first.demodKpSum);
    EXPECT_DOUBLE_EQ(second.demodKdSum, first.demodKdSum);
    EXPECT_DOUBLE_EQ(second.hpfY, first.hpfY);
    EXPECT_DOUBLE_EQ(tuner_debug_api_current_j(&api), cost);
}

TEST(TunerDebugApi, DitherOnceRequiresEnabledAndAdvancesPhase) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    double kp = 1.0, kd = 1.0;
    tuner_debug_api_dither_once(&api, &kp, &kd);  // enabled_=false：不动
    EXPECT_DOUBLE_EQ(kp, 1.0);
    EXPECT_DOUBLE_EQ(kd, 1.0);

    tuner_debug_api_force_enabled(&api, true);
    const double ph0 = tuner_debug_api_snapshot(&api).escPhase;
    tuner_debug_api_dither_once(&api, &kp, &kd);  // 相位 0：sin=0, cos=1 → Kp 不变、Kd +5%
    EXPECT_DOUBLE_EQ(kp, 1.0);
    EXPECT_NEAR(kd, 1.05, 1e-12);
    EXPECT_GT(tuner_debug_api_snapshot(&api).escPhase, ph0);
}

TEST(TunerDebugApi, AccumulateAndEscStepIndividuallyCallable) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    // 单独喂样本（不经过 tick 编排）
    for (int i = 0; i < 100; ++i) tuner_debug_api_accumulate_once(&api, 1.0, 2.0, true);
    tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(s.windowSamples, 100u);
    EXPECT_EQ(s.demodCount, 100u);
    EXPECT_GT(tuner_debug_api_current_j(&api), 0.0);
    // 单独做窗末结算：窗口与解调累积清空
    double kp = s.curKp, kd = s.curKd;
    tuner_debug_api_esc_step_once(&api, &kp, &kd);
    s = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(s.windowSamples, 0u);
    EXPECT_EQ(s.demodCount, 0u);
}

TEST(TunerDebugApi, ClampUpdateLimitsAndAbsFloor) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    // 比例上限：old=1.0 → ±0.1
    EXPECT_DOUBLE_EQ(tuner_debug_api_clamp_update(&api, 2.0, 1.0), 1.1);
    EXPECT_DOUBLE_EQ(tuner_debug_api_clamp_update(&api, 0.0, 1.0), 0.9);
    // 绝对下限：old=0 时仍能走 1e-3（P11 锁死回归）
    EXPECT_DOUBLE_EQ(tuner_debug_api_clamp_update(&api, 1.0, 0.0), 1e-3);
}

TEST(TunerDebugApi, OscFeedAndReset) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    // 喂两个完整正弦周期（幅值 2°，峰-峰 4°）
    for (int i = 0; i < 200; ++i) {
        const double ph = 2.0 * 3.14159265358979 * i / 100.0;
        tuner_debug_api_osc_feed(&api, 2.0 * std::sin(ph));
    }
    EXPECT_NEAR(tuner_debug_api_osc_amplitude(&api), 4.0, 0.5);
    tuner_debug_api_osc_reset(&api);
    EXPECT_DOUBLE_EQ(tuner_debug_api_osc_amplitude(&api), 0.0);
}

TEST(TunerDebugApi, RevertRebaseSuspend) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    tuner_debug_api_force_gradient(&api, 0.5, -0.5);
    for (int i = 0; i < 10; ++i) tuner_debug_api_accumulate_once(&api, 1.0, 1.0, true);

    tuner_debug_api_rebase_esc(&api);  // 清梯度与窗口，保留基线
    tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_DOUBLE_EQ(s.gradKp, 0.0);
    EXPECT_EQ(s.windowSamples, 0u);
    EXPECT_TRUE(s.baselineEstablished);

    double kp = 0, kd = 0;
    tuner_debug_api_revert_to_baseline(&api, &kp, &kd);
    EXPECT_DOUBLE_EQ(kp, s.baselineKp);
    EXPECT_DOUBLE_EQ(kd, s.baselineKd);

    tuner_debug_api_suspend(&api);  // 清测量、留基线
    s = tuner_debug_api_snapshot(&api);
    EXPECT_FALSE(s.enabled);
    EXPECT_TRUE(s.baselineEstablished);
    EXPECT_EQ(s.winCounter, 0u);
}

TEST(TunerDebugApi, ForceGainsBypassesGate_DebugOnly) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    // 这组增益必然不过稳定门（Kp<0），force 路径照样写入——确属旁路
    tuner_debug_api_force_gains(&api, -1.0, 999.0);
    const tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_DOUBLE_EQ(s.curKp, -1.0);
    EXPECT_DOUBLE_EQ(s.curKd, 999.0);
    // 基线未被污染
    double kpExp, kdExp;
    ASSERT_TRUE(auto_tuner_pole_placement(K_SHIP, T_SHIP, 0.85, 0.20, &kpExp, &kdExp));
    EXPECT_DOUBLE_EQ(s.baselineKp, kpExp);
}

TEST(TunerDebugApi, SettleWindowOnceAcceptsOrReverts) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    for (int i = 0; i < 100; ++i) tuner_debug_api_accumulate_once(&api, 1.0, 2.0, true);
    const double kpBefore = tuner_debug_api_snapshot(&api).curKp;
    // 辨识估计有效：裁决后 curKp 被持久化（或回退到基线），窗口被清空
    tuner_debug_api_settle_window_once(&api, true, K_SHIP, T_SHIP);
    tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(s.windowSamples, 0u);
    EXPECT_TRUE(s.baselineEstablished);
    // 强制注入必过门的坏增益（Kp 极大 → 带宽超上限），裁决应回退基线
    tuner_debug_api_force_gains(&api, 1e6, 1e6);
    tuner_debug_api_force_gradient(&api, 1e6, 1e6);
    for (int i = 0; i < 10; ++i) tuner_debug_api_accumulate_once(&api, 1.0, 1.0, true);
    tuner_debug_api_settle_window_once(&api, true, K_SHIP, T_SHIP);
    s = tuner_debug_api_snapshot(&api);
    EXPECT_LT(s.curKp, 100.0);  // 被稳定门拦下并回退，而非接受 1e6 级增益
    (void)kpBefore;
}

TEST(TunerDebugApi, SetParamsRoundTripAndResetsState) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    auto_tuner_params_t p = *tuner_debug_api_params(&api);
    p.escAmp = 0.08;
    p.escFreq = 0.10;
    tuner_debug_api_set_params(&api, &p);
    EXPECT_DOUBLE_EQ(tuner_debug_api_params(&api)->escAmp, 0.08);
    EXPECT_DOUBLE_EQ(tuner_debug_api_params(&api)->escFreq, 0.10);
    // setParams 语义：复位调参器（基线/测量全清）——调用方必须知情
    EXPECT_FALSE(tuner_debug_api_snapshot(&api).baselineEstablished);
}

TEST(TunerDebugApi, TickThroughApiMatchesDirectTick) {
    auto_tuner_t t1, t2;
    auto_tuner_init(&t1);
    auto_tuner_init(&t2);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t1);
    tuner_input_t in;
    in.headingRefDeg = 10.0; in.headingDeg = 9.0; in.rudderDeg = 1.0;
    in.speedKn = 12.0; in.dt = 0.02; in.schedKp = 1.0; in.schedKd = 2.0;
    in.id.excited = true; in.id.valid = true; in.id.K = K_SHIP; in.id.T = T_SHIP;
    for (int i = 0; i < 50; ++i) {
        const gain_command_t g1 = tuner_debug_api_tick(&api, &in);
        const gain_command_t g2 = auto_tuner_tick(&t2, &in);
        EXPECT_DOUBLE_EQ(g1.Kp, g2.Kp);
        EXPECT_DOUBLE_EQ(g1.Kd, g2.Kd);
    }
    EXPECT_TRUE(tuner_debug_api_snapshot(&api).baselineEstablished);
}

TEST(TunerDebugApi, ForceBaselineClearsEscMeasurementLikeEstablishBaseline) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    // 弄脏 ESC 测量状态：窗口样本/解调累积/梯度/载波因果
    for (int i = 0; i < 10; ++i) ASSERT_TRUE(tuner_debug_api_accumulate_once(&api, 1.0, 0.5, true));
    tuner_debug_api_force_gradient(&api, 1e-3, -2e-3);
    double kp = 1.6, kd = 8.6;
    ASSERT_TRUE(tuner_debug_api_dither_once(&api, &kp, &kd));
    tuner_debug_snapshot_t s = tuner_debug_api_snapshot(&api);
    ASSERT_EQ(s.windowSamples, 10u);
    ASSERT_EQ(s.demodCount, 10u);
    ASSERT_NE(s.gradKp, 0.0);
    // 人工标定注入：与 establish_baseline 一致，ESC 测量状态必须同步重锚，
    // 否则跨注入点采集的旧测量会污染紧随其后的在线窗末结算
    tuner_debug_api_force_baseline(&api, 1.7, 9.0);
    s = tuner_debug_api_snapshot(&api);
    EXPECT_TRUE(s.baselineEstablished);
    EXPECT_DOUBLE_EQ(s.baselineKp, 1.7);
    EXPECT_DOUBLE_EQ(s.baselineKd, 9.0);
    EXPECT_DOUBLE_EQ(s.curKp, 1.7);
    EXPECT_DOUBLE_EQ(s.curKd, 9.0);
    EXPECT_EQ(s.windowSamples, 0u);
    EXPECT_EQ(s.sampleCount, 0u);
    EXPECT_EQ(s.demodCount, 0u);
    EXPECT_DOUBLE_EQ(s.demodKpSum, 0.0);
    EXPECT_DOUBLE_EQ(s.demodKdSum, 0.0);
    EXPECT_DOUBLE_EQ(s.gradKp, 0.0);
    EXPECT_DOUBLE_EQ(s.gradKd, 0.0);
    EXPECT_DOUBLE_EQ(s.hpfY, 0.0);
    // 漂移锚点保持既有模型（不更新 base_k_/base_t_）
    EXPECT_DOUBLE_EQ(s.baseK, K_SHIP);
    EXPECT_DOUBLE_EQ(s.baseT, T_SHIP);
}

TEST(TunerDebugApi, AccumulateOnceDemodPhaseMatchesOnlineTick) {
    // 在线 tick 用上一控制区间实际施加的载波相位（applied_phase_）解调；
    // 调试原语必须同因果。同一激励分别走在线 tick 与 dither_once+accumulate_once，
    // 窗口统计与解调累积应逐位一致（修复前调试侧相位差一拍，累积明显分叉）。
    auto_tuner_t online, dbg;
    auto_tuner_init(&online);
    auto_tuner_init(&dbg);
    id_snapshot_t snap;
    snap.excited = true; snap.valid = true; snap.K = K_SHIP; snap.T = T_SHIP;
    ASSERT_TRUE(auto_tuner_establish_baseline(&online, &snap));
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &dbg);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    tuner_input_t in;
    in.headingRefDeg = 10.0; in.headingDeg = 9.0; in.rudderDeg = 0.0;
    in.speedKn = 12.0; in.dt = 0.02; in.schedKp = 1.6; in.schedKd = 8.6;
    in.id.excited = false; in.id.valid = true; in.id.K = K_SHIP; in.id.T = T_SHIP;
    // 在线第 1 拍尚无已施加载波：不累积，只产生第一拍载波；调试侧用一次
    // dither_once 对齐这一拍
    auto_tuner_tick(&online, &in);
    double kp = 1.6, kd = 8.6;
    ASSERT_TRUE(tuner_debug_api_dither_once(&api, &kp, &kd));
    for (int k = 1; k < 200; ++k) {
        const double h = 9.0 + 0.5 * std::sin(2.0 * 3.14159265358979 * k / 50.0);
        in.headingDeg = h;
        auto_tuner_tick(&online, &in);
        const double e = ar_angle_diff_deg(10.0, h);
        ASSERT_TRUE(tuner_debug_api_accumulate_once(&api, e, 0.0, false));
        kp = 1.6; kd = 8.6;
        ASSERT_TRUE(tuner_debug_api_dither_once(&api, &kp, &kd));
    }
    const tuner_debug_snapshot_t so = tuner_debug_api_snapshot_of(&online);
    const tuner_debug_snapshot_t sd = tuner_debug_api_snapshot(&api);
    ASSERT_EQ(so.sampleCount, 199u);
    EXPECT_EQ(so.sampleCount, sd.sampleCount);
    EXPECT_EQ(so.demodCount, sd.demodCount);
    EXPECT_DOUBLE_EQ(so.demodKpSum, sd.demodKpSum);
    EXPECT_DOUBLE_EQ(so.demodKdSum, sd.demodKdSum);
    EXPECT_DOUBLE_EQ(so.currentJ, sd.currentJ);
}

TEST(TunerDebugApi, PrimitiveFacadesReportWhetherTheyExecuted) {
    // 裁决可见性：被拒执行的原语必须返回 false，CLI 据此报 ERR 而非 OK
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    double kp = 1.0, kd = 1.0;
    // 未启用：dither/step 不动作
    EXPECT_FALSE(tuner_debug_api_dither_once(&api, &kp, &kd));
    EXPECT_DOUBLE_EQ(kp, 1.0);
    EXPECT_DOUBLE_EQ(kd, 1.0);
    EXPECT_FALSE(tuner_debug_api_esc_step_once(&api, &kp, &kd));
    // 无基线/空窗口：settle 不结算
    EXPECT_FALSE(tuner_debug_api_settle_window_once(&api, true, K_SHIP, T_SHIP));
    EXPECT_EQ(tuner_debug_api_snapshot(&api).settledWindows, 0u);
    // 非有限样本被丢弃
    EXPECT_FALSE(tuner_debug_api_accumulate_once(&api, NAN, 0.0, true));
    EXPECT_EQ(tuner_debug_api_snapshot(&api).sampleCount, 0u);
    // 门打开后正常执行
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    EXPECT_TRUE(tuner_debug_api_dither_once(&api, &kp, &kd));
    EXPECT_TRUE(tuner_debug_api_accumulate_once(&api, 1.0, 0.5, true));
    EXPECT_TRUE(tuner_debug_api_settle_window_once(&api, true, K_SHIP, T_SHIP));
    EXPECT_EQ(tuner_debug_api_snapshot(&api).settledWindows, 1u);
}

TEST(TunerDebugApi, CompleteWindowStatisticsAreIndependentOfDiagnosticRing) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    tuner_debug_api_t api;
    tuner_debug_api_init(&api, &t);
    ASSERT_TRUE(tuner_debug_api_establish_baseline(&api, K_SHIP, T_SHIP));
    tuner_debug_api_force_enabled(&api, true);
    for (int i = 0; i < 6400; ++i) tuner_debug_api_accumulate_once(&api, 1, 0, false);
    auto s = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(s.windowSamples, 3000u);
    EXPECT_EQ(s.sampleCount, 6400u);
    EXPECT_NEAR(s.elapsedSec, 128, 1e-8);
    EXPECT_NEAR(s.currentJ, 8190.72, 1e-6);
    EXPECT_EQ(s.settledWindows, 0u);
    tuner_debug_api_settle_window_once(&api, true, K_SHIP, T_SHIP);
    s = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(s.sampleCount, 0u);
    EXPECT_DOUBLE_EQ(s.currentJ, 0);
    EXPECT_EQ(s.lastWindowSamples, 6400u);
    EXPECT_NEAR(s.lastWindowSec, 128, 1e-8);
    EXPECT_NEAR(s.lastJ, 8190.72, 1e-6);
    EXPECT_EQ(s.settledWindows, 1u);
    EXPECT_EQ(s.acceptedWindows + s.revertedWindows, 1u);
    tuner_debug_api_suspend(&api);
    const auto paused = tuner_debug_api_snapshot(&api);
    EXPECT_EQ(paused.settledWindows, s.settledWindows);
    EXPECT_FALSE(paused.escActive);
    EXPECT_EQ(paused.freezeReason, ESC_FROZEN_SUSPENDED);
}

} // namespace
