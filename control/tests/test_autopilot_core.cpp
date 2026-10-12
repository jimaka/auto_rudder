// test_autopilot_core.cpp — 核心集成（对应开发文档 §5 + P9 整改回归）
#include "autopilot_core.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>

TEST(AutopilotCore, DefaultModeIsManual) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    EXPECT_EQ(autopilot_core_mode(&ap), AP_MODE_MANUAL);
}

TEST(AutopilotCore, ManualPassesRudderThrough) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
    sensor_input_t s = {0, 0, 7.5, 10, 0};
    EXPECT_NEAR(autopilot_core_step(&ap, &s, 0.02), 7.5, 1e-9);
}

TEST(AutopilotCore, AutoHeadingProducesNonzeroRudder) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    double cmd = autopilot_core_step(&ap, &s, 0.02);
    EXPECT_GT(std::abs(cmd), 0.0);
}

TEST(AutopilotCore, SetModeResetsState) {
    // P9 整改：切模式应清理状态
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    for (int k = 0; k < 50; ++k) autopilot_core_step(&ap, &s, 0.02);  // 累积状态
    // 切回 MANUAL 再切 AUTO_HEADING，PD 状态应被清
    autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    double cmd = autopilot_core_step(&ap, &s, 0.02);  // 首拍，应从 0 基准开始
    // 首拍舵速限幅：cmd 应 ≤ 0.2°（从 prevOut=0 起算）
    EXPECT_LE(std::abs(cmd), 0.2 + 1e-9);
}

TEST(AutopilotCore, HoldFreezesLastRudder) {
    // P9 整改：HOLD 保持上一拍舵角，而非输出 0
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    double lastCmd = 0;
    for (int k = 0; k < 100; ++k) { lastCmd = autopilot_core_step(&ap, &s, 0.02); }
    // 切 HOLD
    autopilot_core_set_mode(&ap, AP_MODE_HOLD);
    double holdCmd = autopilot_core_step(&ap, &s, 0.02);
    EXPECT_NEAR(holdCmd, lastCmd, 1e-9);  // 冻结上一拍
}

TEST(AutopilotCore, HoldThenManualClears) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    for (int k = 0; k < 50; ++k) autopilot_core_step(&ap, &s, 0.02);
    autopilot_core_set_mode(&ap, AP_MODE_HOLD);
    autopilot_core_step(&ap, &s, 0.02);
    autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
    sensor_input_t s2 = {0, 0, 5.0, 10, 0};
    EXPECT_NEAR(autopilot_core_step(&ap, &s2, 0.02), 5.0, 1e-9);  // MANUAL 透传
}

TEST(AutopilotCore, HighSpeedDisablesTuner) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 20.0, 0};  // 20 kn > 15 kn 去激活阈值
    autopilot_core_step(&ap, &s, 0.02);
    EXPECT_FALSE(autopilot_core_tuner(&ap)->enabled_);
}

TEST(AutopilotCore, LowSpeedEnablesTuner) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10.0, 0};  // 10 kn < 15 kn
    autopilot_core_step(&ap, &s, 0.02);
    EXPECT_TRUE(autopilot_core_tuner(&ap)->enabled_);
}

TEST(AutopilotCore, ManeuverCompletesToAutoHeading) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t nLegs = maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 15.0, 90.0);
    autopilot_core_start_maneuver(&ap, legs, nLegs);
    EXPECT_EQ(autopilot_core_mode(&ap), AP_MODE_AUTO_MANEUVER);
    sensor_input_t s = {0, 0, 0, 10, 0};
    double hdg = 0.0;
    double prevCmd = 0.0, completionCmd = 0.0;
    bool gotCompletion = false;
    for (int k = 0; k < 2000 && autopilot_core_mode(&ap) == AP_MODE_AUTO_MANEUVER; ++k) {
        s.headingDeg = hdg;
        s.rateDegS = 5.0;
        s.rudderDeg = prevCmd;  // 舵面跟随指令
        hdg += 5.0 * 0.02;
        const double cmd = autopilot_core_step(&ap, &s, 0.02);
        if (autopilot_core_mode(&ap) == AP_MODE_AUTO_HEADING && !gotCompletion) {
            completionCmd = cmd;      // 机动完成拍的输出
            gotCompletion = true;
        }
        prevCmd = cmd;
    }
    EXPECT_EQ(autopilot_core_mode(&ap), AP_MODE_AUTO_HEADING);  // 完成后回到 AUTO_HEADING
    ASSERT_TRUE(gotCompletion);
    // P11 整改：完成拍必须输出 PD 闭环结果（经舵速限幅），而非 0 初始值瞬跳。
    // 本场景：完成时舵角 15°，完成拍 e=0 进入死区，输出限幅回中 15-0.2=14.8
    EXPECT_GT(completionCmd, 0.0);
    EXPECT_NEAR(completionCmd, 14.8, 1e-9);
    EXPECT_LE(std::abs(completionCmd - 15.0), 10.0 * 0.02 + 1e-9);  // ddMax·dt
}

// P11 整改回归：切入 AUTO_HEADING 的首拍以实际舵角为舵速限幅基准，
//               舵令不得从 0° 爬升
TEST(AutopilotCore, EnterAutoHeadingSeedsRudderBaseline) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    // 先把舵角指令跑到 10°（0.2°/拍 × 50 拍）
    double lastCmd = 0.0;
    for (int k = 0; k < 50; ++k) lastCmd = autopilot_core_step(&ap, &s, 0.02);
    EXPECT_NEAR(lastCmd, 10.0, 1e-9);
    // HOLD 冻结舵角，实际舵面保持在 10°
    autopilot_core_set_mode(&ap, AP_MODE_HOLD);
    s.rudderDeg = 10.0;
    autopilot_core_step(&ap, &s, 0.02);
    // 切回 AUTO_HEADING：首拍输出应从 10° 基准出发（≤ ddMax·dt），而非从 0 爬升
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    const double cmd = autopilot_core_step(&ap, &s, 0.02);
    EXPECT_NEAR(cmd, 10.0, 10.0 * 0.02 + 1e-9);
    EXPECT_GT(cmd, 1.0);  // 明确不在 0 附近
}

// P11 整改回归：ESC 基线建立后，扰动载波真实叠加到 PD 实际增益
TEST(AutopilotCore, EscDitherReachesPdGainsAfterBaseline) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    // 加快载波便于观察（1 s 周期）
    auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&ap));
    tp.escFreq = 2.0 * M_PI;
    autopilot_core_set_tuner_params(&ap, &tp);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10, 0};

    // 合成 Nomoto 数据驱动在线辨识：±25° Z 形（8/3 拍保持），K=0.2 T=8
    // 辨识器每 50 拍（1 s）采样一次，收敛后极点配置建立基线（Kp≈1.6）
    const double K = 0.2, T = 8.0;
    double r = 0.0;
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    double schedKp = 0.0;
    bool baselineSeen = false;
    for (int k = 0; k < 400 * 50 && !baselineSeen; ++k) {
        if (k % 50 == 0) {  // 每秒推进一次合成激励
            const double d = dval[phase];
            r = (K * d * 1.0 + T * r) / (1.0 + T);
            s.rudderDeg = d;
            s.rateDegS = r;
            if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
        }
        autopilot_core_step(&ap, &s, 0.02);
        const double kpNow = pd_controller_params(autopilot_core_pd(&ap))->Kp;
        if (k == 0) schedKp = kpNow;  // 调度表增益（10 kn 海况 0 → 1.2）
        // 极点配置目标 Kp = 0.2²·8/0.2 = 1.6，与调度值 1.2 可区分
        // （阈值放宽到 ±0.2：同拍窗口结算可能先钳一步 ±10%）
        if (std::abs(kpNow - 1.6) < 0.2) baselineSeen = true;
    }
    ASSERT_TRUE(baselineSeen) << "极点配置基线未建立（schedKp=" << schedKp << "）";
    // 基线建立后：一个完整载波周期内，实际增益应覆盖 ±escAmp 相对调制
    double mn = 1e9, mx = -1e9;
    for (int k = 0; k < 100; ++k) {  // 2 s = 2 个整周期
        if (k % 50 == 0) {
            const double d = dval[phase];
            r = (K * d * 1.0 + T * r) / (1.0 + T);
            s.rudderDeg = d;
            s.rateDegS = r;
            if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
        }
        autopilot_core_step(&ap, &s, 0.02);
        const double kpNow = pd_controller_params(autopilot_core_pd(&ap))->Kp;
        mn = std::min(mn, kpNow); mx = std::max(mx, kpNow);
    }
    EXPECT_GT(mx - mn, 0.5 * 2.0 * tp.escAmp * 1.6);  // 至少一半理论峰-峰
}

TEST(AutopilotCore, NoBaselinePassesScheduleGainsThrough) {
    // R1（替代被删除的 runEscTuning 的 P9 用例）：基线未建立时，
    // tick 不结算、不扰动——调度增益原样直通到 PD
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    const gain_point_t table[] = {{0.0, 100.0, 0, 1.2, 0.5}};  // 辨识度高的调度值
    gain_schedule_set_table(autopilot_core_schedule_mut(&ap), table, 1);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    EXPECT_FALSE(autopilot_core_tuner(&ap)->baseline_established_);
    for (int k = 0; k < 100; ++k) autopilot_core_step(&ap, &s, 0.02);
    EXPECT_NEAR(pd_controller_params(autopilot_core_pd(&ap))->Kp, 1.2, 1e-9);
    EXPECT_NEAR(pd_controller_params(autopilot_core_pd(&ap))->Kd, 0.5, 1e-9);
    EXPECT_FALSE(autopilot_core_tuner(&ap)->baseline_established_);  // 无激励，基线不建立
    // 空洞#6 整改：精确冻结原因——基线缺失时 ESC 以 NO_BASELINE 冻结（直通不受影响）
    EXPECT_EQ(autopilot_core_tuner(&ap)->freeze_reason_, ESC_FROZEN_NO_BASELINE);
    EXPECT_FALSE(autopilot_core_tuner(&ap)->esc_active_);
}

// P12 整改回归：ESC 拥有增益后，辨识更新不再盲目覆写；
//               K/T 漂移超阈值时才走显式重基线（增益跳到新配置）
// 场景（与探针核对过的确定性时序）：合成辨识驱动 (K=0.2,T=8) → 基线链收敛到
//   placement≈(1.588, 8.30)；t=200s 切换 T=12（K 不变）。RLS 缓慢再收敛期间
//   （t≈270s，T̂≈9.1，较基线估计 +19% < 25% 阈值）增益必须仍钉在旧基线——
//   旧实现此时每秒都被覆写到 placement≈(2.0, 12+)；t≈284s 漂移越阈触发显式
//   重基线，增益跳到新 placement≈(2.12, 12.54) 并保持。
TEST(AutopilotCore, IdentUpdatesDoNotOverwriteEscGains) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&ap));
    tp.escFreq = 2.0 * M_PI;   // 1 s 载波：50 拍均值恰好整周期去抖
    tp.windowSec = 10.0;       // 缩短 ESC 窗口加快测试
    autopilot_core_set_tuner_params(&ap, &tp);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10, 0};

    // 合成 Nomoto 数据驱动在线辨识：±25° Z 形（8/3 拍保持）
    double K = 0.2, T = 8.0;
    double r = 0.0;
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    auto step1s = [&]() {  // 跑 50 拍（1 s），推进一次合成激励
        const double d = dval[phase];
        r = (K * d * 1.0 + T * r) / (1.0 + T);
        s.rudderDeg = d;
        s.rateDegS = r;
        if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
        for (int k = 0; k < 50; ++k) autopilot_core_step(&ap, &s, 0.02);
    };
    // 50 拍（载波整周期）PD 增益均值 = 去抖后的 ESC 持久增益
    auto gainCenter = [&](double& kpC, double& kdC) {
        kpC = 0.0; kdC = 0.0;
        for (int k = 0; k < 50; ++k) {
            autopilot_core_step(&ap, &s, 0.02);
            kpC += pd_controller_params(autopilot_core_pd(&ap))->Kp;
            kdC += pd_controller_params(autopilot_core_pd(&ap))->Kd;
        }
        kpC /= 50.0; kdC /= 50.0;
    };

    // 阶段1：(K=0.2,T=8) 驱动 200 s，基线链收敛到 placement≈(1.588, 8.30)
    for (int sec = 0; sec < 199; ++sec) step1s();
    double KpB, KdB;
    gainCenter(KpB, KdB);  // 第 200 s
    EXPECT_NEAR(KpB, 1.588, 0.10);
    EXPECT_NEAR(KdB, 8.30, 0.50);

    // 阶段2：切换 T=12（K 不变），RLS 缓慢再收敛
    T = 12.0;
    for (int sec = 0; sec < 70; ++sec) step1s();  // t≈270 s
    // 检查点1：估计已明显移动（T̂>8.6，较基线估计 +13% 以上），但 25% 阈值未到，
    //          增益必须仍钉在旧基线（盲目覆写实现此时已跳到 placement≈(2.0,12+)）
    EXPECT_GT(nomoto_identifier_get_t(autopilot_core_identifier(&ap)), 8.6)
        << "辨识未跟上新对象，测试前提不成立";
    double Kp1, Kd1;
    gainCenter(Kp1, Kd1);
    EXPECT_NEAR(Kp1, KpB, 0.06) << "Kp 被辨识更新覆写";
    EXPECT_NEAR(Kd1, KdB, 0.40) << "Kd 被辨识更新覆写";

    // 阶段3：继续再收敛，t≈284 s 漂移越阈 → 显式重基线
    for (int sec = 0; sec < 118; ++sec) step1s();  // t≈389 s
    double Kp2, Kd2;
    gainCenter(Kp2, Kd2);
    // 增益必须已跳到新 placement≈(2.12, 12.54)（显式重基线路径）
    EXPECT_NEAR(Kp2, 2.12, 0.15);
    EXPECT_NEAR(Kd2, 12.54, 0.80);
    EXPECT_GT(Kd2 - KdB, 3.0) << "未发生显式重基线";
}

// P12 整改回归：稳定门回退路径保留——ESC 更新被四条件检查拒绝时，
//               增益必须回到极点配置基线（而不是停在 ESC 试出界的位置）
// 时序：基线收敛后先注入与 Kp 载波负相关的成本（e 恒正，不触发振荡检测），
//   ESC 更新被接受、Kp 上移；再改注零均值振荡误差（峰-峰 12° > oscMax 5°）。
// 排查发现2整改：振荡超阈不再对全部候选同值否决（旧实现每拍 TUNER_ERROR、
//   保持上拍舵令、回退不可达），而是确定性回退基线 + 冻结 ESC
//   （ESC_FROZEN_OSCILLATION）——输出保持有效、状态 AP_CONTROL_OK。
TEST(AutopilotCore, UnsafeOscillationRevertsToBaselineAndFreezesEsc) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&ap));
    tp.escFreq = 2.0 * M_PI;   // 1 s 载波（50 拍整周期）
    tp.windowSec = 10.0;       // 500 拍窗口
    autopilot_core_set_tuner_params(&ap, &tp);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10, 0};

    double K = 0.2, T = 8.0;
    double r = 0.0;
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    int k0 = -1;              // 基线建立拍（载波相位原点）
    double schedKp = 0.0;
    long kGlobal = 0;
    // 跑 50 拍（1 s）；eFn 为空则 heading=0（e=0），否则按拍注入航向误差
    auto run1s = [&](double (*eFn)(long, int)) {
        const double d = dval[phase];
        r = (K * d * 1.0 + T * r) / (1.0 + T);
        s.rudderDeg = d;
        s.rateDegS = r;
        if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
        for (int k = 0; k < 50; ++k, ++kGlobal) {
            if (eFn) s.headingDeg = -eFn(kGlobal, k0);  // e = -heading（ref=0）
            autopilot_core_step(&ap, &s, 0.02);
            if (kGlobal == 0) schedKp = pd_controller_params(autopilot_core_pd(&ap))->Kp;
            if (k0 < 0 && std::abs(pd_controller_params(autopilot_core_pd(&ap))->Kp - schedKp) > 0.01 * schedKp)
                k0 = kGlobal;  // 首次极点配置接管的拍
        }
    };
    auto gainCenter = [&](double& kpC, double& kdC) {
        kpC = 0.0; kdC = 0.0;
        for (int k = 0; k < 50; ++k, ++kGlobal) {
            autopilot_core_step(&ap, &s, 0.02);
            kpC += pd_controller_params(autopilot_core_pd(&ap))->Kp;
            kdC += pd_controller_params(autopilot_core_pd(&ap))->Kd;
        }
        kpC /= 50.0; kdC /= 50.0;
    };

    // 阶段1：驱动 200 s 收敛基线（e=0）
    for (int sec = 0; sec < 199; ++sec) run1s(nullptr);
    ASSERT_GE(k0, 0) << "极点配置基线未建立";
    double KpB, KdB;
    gainCenter(KpB, KdB);
    EXPECT_NEAR(KpB, 1.588, 0.10);
    EXPECT_NEAR(KdB, 8.30, 0.50);

    // 阶段2：注入 e = 5-3·sin(载波相位)（恒正 → 振荡检测无过零，幅值保持 0），
    //        成本与 Kp 载波负相关 → 梯度使 Kp 上移，更新被接受
    for (int sec = 0; sec < 25; ++sec) {
        run1s([](long k, int base) {
            return 5.0 - 3.0 * std::sin(2.0 * M_PI * static_cast<double>(k - base) / 50.0);
        });
    }
    double KpUp, KdUp;
    gainCenter(KpUp, KdUp);
    EXPECT_GT(KpUp, KpB * 1.04) << "ESC 未能在稳定门放行时上调 Kp";

    // 发现2整改：峰-峰超门时确定性地回退基线并冻结 ESC——输出保持有效，
    // 不再报 AP_CONTROL_TUNER_ERROR、不再"保持上拍舵令"。
    bool frozen = false;
    for (int k = 0; k < 250; ++k) {
        s.headingDeg = -6.0 * std::sin(2.0 * M_PI * k / 50.0);
        const auto out = autopilot_core_step_checked(&ap, &s, 0.02);
        EXPECT_EQ(out.status, AP_CONTROL_OK) << "k=" << k;
        EXPECT_TRUE(out.valid) << "k=" << k;
        if (!frozen && ap.tuner_.freeze_reason_ == ESC_FROZEN_OSCILLATION) {
            frozen = true;
            EXPECT_GT(oscillation_detector_amplitude(&ap.tuner_.osc_detector_),
                      ap.tuner_.p_.oscMax);
            EXPECT_DOUBLE_EQ(ap.tuner_.cur_kp_, ap.tuner_.baseline_kp_);  // 精确回退基线
            EXPECT_DOUBLE_EQ(ap.tuner_.cur_kd_, ap.tuner_.baseline_kd_);
            EXPECT_FALSE(ap.tuner_.esc_active_);
            EXPECT_EQ(ap.tuner_.window_sample_count_, 0u);
        }
    }
    ASSERT_TRUE(frozen);
    // 冻结期间无载波叠加：PD 实际增益钉在基线
    EXPECT_DOUBLE_EQ(pd_controller_params(autopilot_core_pd(&ap))->Kp, ap.tuner_.baseline_kp_);
    EXPECT_DOUBLE_EQ(pd_controller_params(autopilot_core_pd(&ap))->Kd, ap.tuner_.baseline_kd_);

}

// P12 整改回归：振荡检测在参考机动期间不喂入（测量无效），参考稳定后恢复
TEST(AutopilotCore, OscDetectorStarvedDuringReferenceMotion) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    sensor_input_t s = {0, 0, 0, 10, 0};
    // 参考每 15 s 翻转（--esc Z 形节拍），航向误差 ±8° 摆动：
    // 若检测器照常喂入，幅值会顶到 16° 并锁死稳定门
    double maxAmp = 0.0;
    for (int k = 0; k < 60 * 50; ++k) {  // 60 s
        autopilot_core_set_heading_ref(&ap, (k / 750) % 2 == 0 ? 40.0 : -40.0);
        s.headingDeg = 8.0 * std::sin(2.0 * M_PI * k / 250.0);
        autopilot_core_step(&ap, &s, 0.02);
        maxAmp = std::max(maxAmp,
            oscillation_detector_amplitude(&autopilot_core_tuner(&ap)->osc_detector_));
    }
    EXPECT_DOUBLE_EQ(maxAmp, 0.0);  // 参考机动期间检测器不喂入
    // 参考稳定 30 s 后恢复喂入：±8° 摆动的峰-峰幅值 ≈16°
    autopilot_core_set_heading_ref(&ap, 0.0);
    for (int k = 0; k < 45 * 50; ++k) {
        s.headingDeg = 8.0 * std::sin(2.0 * M_PI * k / 250.0);
        autopilot_core_step(&ap, &s, 0.02);
    }
    EXPECT_GT(oscillation_detector_amplitude(&autopilot_core_tuner(&ap)->osc_detector_), 8.0);
}

// P13 整改回归：机动 HEADING 段必须应用增益调度（此前直接 pd_.update，
// PD 全程停留在默认增益 Kp=1/Kd=0.5，慢船机动闭环形同虚设）
TEST(AutopilotCore, ManeuverHeadingLegAppliesScheduledGains) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    // 安装具有辨识度的调度表增益（区别于默认值 1.0/0.5）
    const gain_point_t table[] = {{0.0, 100.0, 0, 7.25, 33.5}};
    gain_schedule_set_table(autopilot_core_schedule_mut(&ap), table, 1);
    // 单段 HEADING 保持机动（trigger=NONE，永不推进，便于观察稳态增益）
    maneuver_leg_t hold;
    hold.mode = MANEUVER_LEG_MODE_HEADING;
    hold.target = 20.0;
    hold.trigger = MANEUVER_LEG_TRIGGER_NONE;
    hold.threshold = 0.0;
    hold.next = -1;
    autopilot_core_start_maneuver(&ap, &hold, 1);
    sensor_input_t s = {0, 0, 0, 10, 0};
    autopilot_core_step(&ap, &s, 0.02);
    EXPECT_DOUBLE_EQ(pd_controller_params(autopilot_core_pd(&ap))->Kp, 7.25);
    EXPECT_DOUBLE_EQ(pd_controller_params(autopilot_core_pd(&ap))->Kd, 33.5);
}

// P14 回归：自动 Z 形辨识试验——机动期间辨识器被喂入，收官自动辨识并应用极点配置增益
TEST(AutopilotCore, IdentTrialIdentifiesAndAppliesGains) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    const gain_point_t table[] = {{0.0, 100.0, 0, 1.0, 0.5}};  // 未标定冷启动
    gain_schedule_set_table(autopilot_core_schedule_mut(&ap), table, 1);
    auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&ap));
    tp.highSpeedDeactivateKn = -1.0;  // 无 ESC 载波
    autopilot_core_set_tuner_params(&ap, &tp);
    autopilot_core_start_identify_trial(&ap, 20.0, 20.0, 4);
    EXPECT_EQ(autopilot_core_mode(&ap), AP_MODE_AUTO_MANEUVER);
    EXPECT_EQ(autopilot_core_ident_trial_state(&ap), IDENT_TRIAL_RUNNING);
    // 用 K=0.2/T=8 的 Nomoto 模型当船（与 sim/nomoto_plant.h 相同方程）
    double r = 0.0, psi = 0.0, deltaAct = 0.0;
    for (int k = 0; k < 300 * 50 && autopilot_core_ident_trial_state(&ap) == IDENT_TRIAL_RUNNING; ++k) {
        sensor_input_t s = {psi, r, deltaAct, 10.0, 0};
        const double cmd = autopilot_core_step(&ap, &s, 0.02);
        double ddot = (cmd - deltaAct) / 0.3;
        ddot = std::clamp(ddot, -10.0, 10.0);
        deltaAct = std::clamp(deltaAct + ddot * 0.02, -35.0, 35.0);
        r += (0.2 * deltaAct - r) / 8.0 * 0.02;
        psi += r * 0.02;
    }
    ASSERT_EQ(autopilot_core_ident_trial_state(&ap), IDENT_TRIAL_OK);
    EXPECT_TRUE(nomoto_identifier_valid(autopilot_core_identifier(&ap)));
    EXPECT_NEAR(nomoto_identifier_get_k(autopilot_core_identifier(&ap)), 0.2, 0.05);
    EXPECT_NEAR(nomoto_identifier_get_t(autopilot_core_identifier(&ap)), 8.0, 2.0);
    // 试验后增益 = 极点配置 (ζ=0.85, ωn=0.2)：Kp=ωn²T/K=1.6，Kd=(2ζωnT−1)/K=8.6
    EXPECT_NEAR(pd_controller_params(autopilot_core_pd(&ap))->Kp, 1.6, 0.8);
    EXPECT_NEAR(pd_controller_params(autopilot_core_pd(&ap))->Kd, 8.6, 4.0);
    EXPECT_EQ(autopilot_core_mode(&ap), AP_MODE_AUTO_HEADING);
}

TEST(AutopilotCore, ManeuverEntryUsesActualRudderForBothLegTypes) {
    for (auto legMode : {MANEUVER_LEG_MODE_RUDDER, MANEUVER_LEG_MODE_HEADING}) {
        for (double actual : {-20.03, 20.03}) {
            for (bool fromHold : {false, true}) {
                autopilot_core_t ap;
                autopilot_core_init(&ap);
                sensor_input_t s = {0, 0, actual, 10, 0};
                autopilot_core_step(&ap, &s, .02);
                if (fromHold) autopilot_core_set_mode(&ap, AP_MODE_HOLD);
                maneuver_leg_t leg = maneuver_leg_default();
                leg.mode = legMode;
                leg.target = -25.0;
                autopilot_core_start_maneuver(&ap, &leg, 1);
                auto out = autopilot_core_step_checked(&ap, &s, .02);
                ASSERT_TRUE(out.valid);
                EXPECT_EQ(out.status, AP_CONTROL_OK);
                EXPECT_LE(std::abs(out.rudderCmdDeg - actual), .2 + 1e-12);
                EXPECT_NEAR(out.rudderCmdDeg / .1, std::round(out.rudderCmdDeg / .1), 1e-10);
                EXPECT_FALSE(ap.pending_baseline_);
            }
        }
    }
}

TEST(AutopilotCore, IdentifyAndExplicitModeEntryUseActualRudder) {
    for (bool explicitMode : {false, true}) {
        autopilot_core_t ap;
        autopilot_core_init(&ap);
        sensor_input_t s = {0, 0, -20, 10, 0};
        autopilot_core_start_identify_trial(&ap, 20, 20, 4);
        if (explicitMode) {
            autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
            autopilot_core_set_mode(&ap, AP_MODE_AUTO_MANEUVER);
        }
        const auto out = autopilot_core_step_checked(&ap, &s, .02);
        ASSERT_TRUE(out.valid);
        EXPECT_EQ(out.status, AP_CONTROL_OK);
        EXPECT_NEAR(out.rudderCmdDeg, -19.8, 1e-12);
        if (!explicitMode) { EXPECT_EQ(ap.ident_trial_, IDENT_TRIAL_RUNNING); }
    }
}

TEST(AutopilotCore, InvalidAutomaticSamplesHoldOutputAndRecover) {
    const double badValues[] = {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    double sensor_input_t::* fields[] = {&sensor_input_t::headingDeg, &sensor_input_t::rateDegS,
                                        &sensor_input_t::rudderDeg, &sensor_input_t::speedKn};
    for (auto field : fields) {
        for (double bad : badValues) {
            autopilot_core_t ap;
            autopilot_core_init(&ap);
            autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
            autopilot_core_set_heading_ref(&ap, 30);
            sensor_input_t s = {0, 0, 0, 10, 0};
            auto good = autopilot_core_step_checked(&ap, &s, .02);
            const auto count = ap.tuner_.win_counter_;
            const double elapsed = ap.identifier_.elapsed;
            const double saved = s.*field;
            s.*field = bad;
            auto out = autopilot_core_step_checked(&ap, &s, .02);
            EXPECT_TRUE(out.valid);
            EXPECT_EQ(out.status, AP_CONTROL_INVALID_INPUT);
            EXPECT_DOUBLE_EQ(out.rudderCmdDeg, good.rudderCmdDeg);
            EXPECT_EQ(ap.tuner_.win_counter_, count);
            EXPECT_DOUBLE_EQ(ap.identifier_.elapsed, elapsed);
            s.*field = saved;
            double previous = out.rudderCmdDeg;
            for (int k = 0; k < 1000; ++k) {
                out = autopilot_core_step_checked(&ap, &s, .02);
                ASSERT_EQ(out.status, AP_CONTROL_OK);
                ASSERT_TRUE(std::isfinite(out.rudderCmdDeg));
                ASSERT_LE(std::abs(out.rudderCmdDeg - previous), .2 + 1e-12);
                previous = out.rudderCmdDeg;
            }
            EXPECT_TRUE(std::isfinite(ap.identifier_.theta[0]));
            EXPECT_TRUE(std::isfinite(ap.tuner_.cur_kp_));
            EXPECT_DOUBLE_EQ(ap.pd_.prev_deriv_, 0.0);
        }
    }
}

TEST(AutopilotCore, FaultRecoveryRateLimitsFromActualRudder) {
    // 故障窗口内实际舵面偏离保持的舵令时，恢复拍须以实际舵角为舵速限幅基准。
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30);
    sensor_input_t s = {0, 0, 0, 10, 0};
    double cmd = 0;
    for (int k = 0; k < 500; ++k) cmd = autopilot_core_step(&ap, &s, .02);
    EXPECT_DOUBLE_EQ(cmd, 35.0);
    // 航向 NaN 故障期间舵面漂到 -20°（本地操舵/执行器未跟踪保持的舵令）。
    s.headingDeg = std::numeric_limits<double>::quiet_NaN();
    s.rudderDeg = -20;
    for (int k = 0; k < 100; ++k) {
        ASSERT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_INVALID_INPUT);
    }
    s.headingDeg = 0;
    const auto out = autopilot_core_step_checked(&ap, &s, .02);
    ASSERT_EQ(out.status, AP_CONTROL_OK);
    // 修复前恢复拍以旧舵令 +35° 为基准输出 35.0°，与实际舵面脱节 55°。
    EXPECT_NEAR(out.rudderCmdDeg, -19.8, 1e-12);
    EXPECT_LE(std::abs(out.rudderCmdDeg - s.rudderDeg), .2 + 1e-12);
}

// 排查发现2整改：拒帧恢复路径不再清除振荡检测状态——旧实现 suspend 清零
// 振荡检测器与 ref_age，稳定门陷入 ≥30 s 盲期并周期性跳闸自愈。
// 本用例在振荡证据建立后注入单拍故障，验证恢复拍后 amp/ref_age 原样保留。
TEST(AutopilotCore, FaultRecoveryPreservesOscillationEvidence) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 0.0);
    sensor_input_t s = {0, 0, 0, 10, 0};
    // 参考稳定 31 s，跨过 30 s 喂入门限（无基线 → 调度直通，输出始终有效）
    for (int k = 0; k < 1550; ++k) autopilot_core_step(&ap, &s, 0.02);
    // ±6° 振荡（峰-峰 ≈12° > oscMax=5）积累振荡证据
    for (int k = 0; k < 150; ++k) {
        s.headingDeg = 6.0 * std::sin(2.0 * M_PI * k / 50.0);
        autopilot_core_step(&ap, &s, 0.02);
    }
    const double ampBefore =
        oscillation_detector_amplitude(&autopilot_core_tuner(&ap)->osc_detector_);
    const double refAgeBefore = autopilot_core_tuner(&ap)->ref_age_sec_;
    ASSERT_GT(ampBefore, autopilot_core_tuner(&ap)->p_.oscMax);
    // 单拍故障（转向率 NaN）→ 拒帧并置 recovery_pending_；次拍走恢复路径
    s.rateDegS = std::numeric_limits<double>::quiet_NaN();
    ASSERT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_INVALID_INPUT);
    s.rateDegS = 0.0;
    s.headingDeg = 6.0 * std::sin(2.0 * M_PI * 150.0 / 50.0);  // e=0：本拍不结算峰-峰
    ASSERT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_OK);
    // 旧实现此处 amp/ref_age 被清零；现原样保留（ref_age 照常 +dt 累积）
    EXPECT_DOUBLE_EQ(oscillation_detector_amplitude(&autopilot_core_tuner(&ap)->osc_detector_),
                     ampBefore);
    EXPECT_DOUBLE_EQ(autopilot_core_tuner(&ap)->ref_age_sec_, refAgeBefore + 0.02);
}

TEST(AutopilotCore, StartupInvalidOutputIsNotUsable) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    EXPECT_FALSE(autopilot_core_output(&ap).valid);
    EXPECT_EQ(autopilot_core_output(&ap).status, AP_CONTROL_NOT_READY);
    sensor_input_t s = {0, 0, std::numeric_limits<double>::quiet_NaN(), 10, 0};
    auto out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_FALSE(out.valid);
    EXPECT_EQ(out.status, AP_CONTROL_INVALID_INPUT);
    EXPECT_TRUE(std::isfinite(out.rudderCmdDeg));
    autopilot_core_set_mode(&ap, AP_MODE_HOLD);
    EXPECT_FALSE(autopilot_core_step_checked(&ap, nullptr, .02).valid);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    s.rudderDeg = 20;
    out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_TRUE(out.valid);
    EXPECT_EQ(out.status, AP_CONTROL_OK);
    EXPECT_NEAR(out.rudderCmdDeg, 19.8, 1e-12);
}

TEST(AutopilotCore, InvalidReferenceAndPeriodDoNotAdvanceControl) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, 30);
    sensor_input_t s = {0, 0, 0, 10, 0};
    const double previous = autopilot_core_step(&ap, &s, .02);
    const auto count = ap.tuner_.win_counter_;
    const double elapsed = ap.identifier_.elapsed;
    for (double dt : {0.0, -.02, std::numeric_limits<double>::infinity(),
                      std::numeric_limits<double>::quiet_NaN()}) {
        auto out = autopilot_core_step_checked(&ap, &s, dt);
        EXPECT_NE(out.status, AP_CONTROL_OK);
        EXPECT_DOUBLE_EQ(out.rudderCmdDeg, previous);
        EXPECT_DOUBLE_EQ(ap.pd_.p_.dt, .02);
        EXPECT_EQ(ap.tuner_.win_counter_, count);
        EXPECT_DOUBLE_EQ(ap.identifier_.elapsed, elapsed);
    }
    // dt=.005 过输入门禁但违反量化/舵速可行性，须走 PD_ERROR 而非其他拒绝路径。
    {
        auto out = autopilot_core_step_checked(&ap, &s, .005);
        EXPECT_EQ(out.status, AP_CONTROL_PD_ERROR);
        EXPECT_DOUBLE_EQ(out.rudderCmdDeg, previous);
        EXPECT_DOUBLE_EQ(ap.pd_.p_.dt, .02);
        EXPECT_EQ(ap.tuner_.win_counter_, count);
        EXPECT_DOUBLE_EQ(ap.identifier_.elapsed, elapsed);
    }
    autopilot_core_set_heading_ref(&ap, std::numeric_limits<double>::infinity());
    EXPECT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_INVALID_INPUT);
    EXPECT_EQ(ap.tuner_.win_counter_, count);
    autopilot_core_set_heading_ref(&ap, 30);
    EXPECT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_OK);
}

TEST(AutopilotCore, InvalidManeuverObservationAbortsWithoutAdvancing) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_start_identify_trial(&ap, 20, 20, 4);
    sensor_input_t s = {0, 0, 15, 10, 0};
    const double previous = autopilot_core_step(&ap, &s, .02);
    const double elapsed = ap.sequencer_.leg_elapsed;
    const double heading = ap.sequencer_.cum_heading;
    s.headingDeg = std::numeric_limits<double>::infinity();
    auto out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_EQ(out.status, AP_CONTROL_INVALID_INPUT);
    EXPECT_DOUBLE_EQ(out.rudderCmdDeg, previous);
    EXPECT_EQ(ap.mode_, AP_MODE_HOLD);
    EXPECT_EQ(ap.ident_trial_, IDENT_TRIAL_FAILED);
    EXPECT_DOUBLE_EQ(ap.sequencer_.leg_elapsed, elapsed);
    EXPECT_DOUBLE_EQ(ap.sequencer_.cum_heading, heading);
    EXPECT_TRUE(maneuver_sequencer_done(&ap.sequencer_));
    s.headingDeg = 0;
    out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_EQ(out.status, AP_CONTROL_INVALID_INPUT);
    EXPECT_EQ(ap.mode_, AP_MODE_HOLD);
    EXPECT_DOUBLE_EQ(out.rudderCmdDeg, previous);
    // 仅切模式不能重新启用故障前的航向累计和旧航段。
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_MANEUVER);
    s.headingDeg = 30;
    EXPECT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_OK);
    EXPECT_EQ(ap.mode_, AP_MODE_AUTO_HEADING);
    autopilot_core_start_identify_trial(&ap, 20, 20, 4);
    EXPECT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_OK);
    EXPECT_EQ(ap.ident_trial_, IDENT_TRIAL_RUNNING);
}

TEST(AutopilotCore, ManualOnlyRequiresRudderAndRejectsInvalidRudder) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    sensor_input_t s = {nan, nan, 12.5, nan, 0};
    auto out = autopilot_core_step_checked(&ap, &s, 0);
    EXPECT_EQ(out.status, AP_CONTROL_OK);
    EXPECT_DOUBLE_EQ(out.rudderCmdDeg, 12.5);
    s.rudderDeg = nan;
    out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_TRUE(out.valid);
    EXPECT_EQ(out.status, AP_CONTROL_INVALID_INPUT);
    EXPECT_DOUBLE_EQ(out.rudderCmdDeg, 12.5);
}

TEST(AutopilotCore, HugeFiniteHeadingsAndOutOfRangeBaseline) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&ap, std::numeric_limits<double>::max());
    sensor_input_t s = {-std::numeric_limits<double>::max(), 0, 36, 10, 0};
    EXPECT_EQ(autopilot_core_step_checked(&ap, &s, .02).status, AP_CONTROL_INVALID_INPUT);
    EXPECT_TRUE(ap.pending_baseline_);
    s.rudderDeg = 0;
    auto out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_EQ(out.status, AP_CONTROL_OK);
    EXPECT_TRUE(std::isfinite(out.rudderCmdDeg));
    EXPECT_TRUE(std::isfinite(ap.tuner_.cur_kp_));
}

TEST(AutopilotCore, RejectedFirstAutomaticOutputRetainsActualBaseline) {
    for (bool priorManualCommand : {false, true}) {
        autopilot_core_t ap;
        autopilot_core_init(&ap);
        sensor_input_t s = {0, 0, -10, 10, 0};
        if (priorManualCommand) autopilot_core_step(&ap, &s, .02);
        s.rudderDeg = 20;
        const gain_point_t badTable[] = {{0, 100, 0, -1, .5}};
        // 故障注入明确绕过已校验的公开接口，验证下游保护。
        ap.schedule_.table[0] = badTable[0];
        ap.schedule_.count = 1;
        autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
        autopilot_core_set_heading_ref(&ap, 30);
        auto out = autopilot_core_step_checked(&ap, &s, .02);
        EXPECT_EQ(out.status, AP_CONTROL_TUNER_ERROR);
        EXPECT_EQ(out.valid, priorManualCommand);
        EXPECT_TRUE(ap.pending_baseline_);
        const gain_point_t goodTable[] = {{0, 100, 0, 1, .5}};
        gain_schedule_set_table(autopilot_core_schedule_mut(&ap), goodTable, 1);
        out = autopilot_core_step_checked(&ap, &s, .02);
        EXPECT_EQ(out.status, AP_CONTROL_OK);
        EXPECT_TRUE(out.valid);
        EXPECT_NEAR(out.rudderCmdDeg, 20.2, 1e-12);
        EXPECT_FALSE(ap.pending_baseline_);
    }
}

TEST(AutopilotCore, ManualPausePreservesModelAndReseedsMeasurementTime) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    // 为生命周期测试注入已收敛模型及旧锚点，检查模式转换不再跨暂停差分。
    ap.identifier_.theta[0] = .2 * ap.identifier_.params.d_scale;
    ap.identifier_.theta[1] = 8 * ap.identifier_.params.dr_scale;
    ap.identifier_.first = false;
    ap.identifier_.prev_r = 1;
    ap.identifier_.elapsed = .5;
    ap.identifier_.excited = true;
    const auto before = ap.identifier_;
    autopilot_core_set_mode(&ap, AP_MODE_MANUAL);
    sensor_input_t s = {0, -5, 20, 10, 0};
    for (int i = 0; i < 100; ++i) autopilot_core_step(&ap, &s, 1);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    const auto out = autopilot_core_step_checked(&ap, &s, .02);
    EXPECT_EQ(out.status, AP_CONTROL_OK);
    EXPECT_DOUBLE_EQ(ap.identifier_.prev_r, -5);
    EXPECT_DOUBLE_EQ(ap.identifier_.elapsed, 0);
    EXPECT_FALSE(ap.identifier_.excited);
    for (int i = 0; i < 2; ++i) {
        EXPECT_DOUBLE_EQ(ap.identifier_.theta[i], before.theta[i]);
        for (int j = 0; j < 2; ++j) EXPECT_DOUBLE_EQ(ap.identifier_.P[i][j], before.P[i][j]);
    }
}

TEST(AutopilotCore, ManeuverEntryDiscardsEscWindowAndMeasurementHistory) {
    autopilot_core_t ap;
    autopilot_core_init(&ap);
    autopilot_core_set_mode(&ap, AP_MODE_AUTO_HEADING);
    ap.identifier_.theta[0] = .2 * ap.identifier_.params.d_scale;
    ap.identifier_.theta[1] = 8 * ap.identifier_.params.dr_scale;
    const id_snapshot_t snap = {true, true, .2, 8};
    ASSERT_TRUE(auto_tuner_establish_baseline(&ap.tuner_, &snap));
    sensor_input_t s = {0, 0, 0, 10, 0};
    for (int i = 0; i < 100; ++i) autopilot_core_step(&ap, &s, .02);
    ASSERT_GT(ap.tuner_.window_sample_count_, 0u);
    const auto before = ap.identifier_;
    maneuver_leg_t leg = maneuver_leg_default();
    leg.mode = MANEUVER_LEG_MODE_RUDDER;
    leg.target = 20;
    autopilot_core_start_maneuver(&ap, &leg, 1);
    EXPECT_EQ(ap.tuner_.window_sample_count_, 0u);
    EXPECT_EQ(ap.tuner_.demod_count_, 0u);
    EXPECT_FALSE(ap.tuner_.esc_active_);
    EXPECT_DOUBLE_EQ(ap.tuner_.ref_age_sec_, 0);
    EXPECT_TRUE(ap.identifier_.first);
    EXPECT_FALSE(ap.identifier_.excited);
    EXPECT_TRUE(ap.tuner_.baseline_established_);
    for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(ap.identifier_.theta[i], before.theta[i]);
}
