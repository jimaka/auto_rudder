// test_auto_tuner.cpp — 自动优化器（对应开发文档 §3.10 + P2/P4 整改回归）
// R1 深化：编排收进模块后，状态机制测试一律经公有接口 auto_tuner_tick()/
//           auto_tuner_establish_baseline() 驱动——测试与调用方（autopilot_core）
//           跨同一条 seam，无测试专用后门。
// C 移植：生产代码已移植为 C（auto_tuner.h / pd_controller.h），本测试保留 gtest（C++），
//         仅把调用改为 C 接口，断言数值全部保持原样。C 接口按指针接收输入结构体，
//         测试内以按值适配器 tickv/establishBaselineV 保持原"组装即调用"的写法。
#include "auto_tuner.h"
#include "pd_controller.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include "tuner_debug_api.h"

// ---- tick 驱动的测试夹具 ----

// 兴奋且物理合理的辨识快照
static id_snapshot_t makeSnap(double K, double T) {
    id_snapshot_t s;
    s.excited = true; s.valid = true; s.K = K; s.T = T;
    return s;
}

// 中性快照（excited=false, valid=false，不触发周期评估；对应原 IdSnapshot{} 值初始化）
static id_snapshot_t neutralSnap(void) {
    id_snapshot_t s = {};
    return s;
}

// 组装一拍 tick 输入（dt 固定 0.02 s，与生产 50 Hz 约定一致）
static tuner_input_t mkInput(double ref, double heading, double rudder, double speed,
                             double schedKp, double schedKd, id_snapshot_t snap) {
    tuner_input_t in;
    in.headingRefDeg = ref; in.headingDeg = heading; in.rudderDeg = rudder;
    in.speedKn = speed; in.dt = 0.02;
    in.schedKp = schedKp; in.schedKd = schedKd;
    in.id = snap;
    return in;
}

// auto_tuner_tick 按指针接收输入：按值适配器，保持原 t.tick(mkInput(...)) 调用形态
static gain_command_t tickv(auto_tuner_t* t, tuner_input_t in) {
    return auto_tuner_tick(t, &in);
}

// auto_tuner_establish_baseline 同理（按值适配）
static bool establishBaselineV(auto_tuner_t* t, id_snapshot_t snap) {
    return auto_tuner_establish_baseline(t, &snap);
}

TEST(AutoTuner, PolePlacementProducesTargetZetaWn) {
    double Kp, Kd;
    ASSERT_TRUE(auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.25, &Kp, &Kd));
    const double K = 0.2, T = 8.0;
    const double wn = std::sqrt(Kp * K / T);
    const double zeta = (1.0 + Kd * K) / (2.0 * std::sqrt(T * Kp * K));
    EXPECT_NEAR(wn, 0.25, 1e-6);
    EXPECT_NEAR(zeta, 0.85, 1e-3);
}

TEST(AutoTuner, PolePlacementRejectsDegenerate) {
    double Kp, Kd;
    EXPECT_FALSE(auto_tuner_pole_placement(0.0, 8.0, 0.85, 0.25, &Kp, &Kd));
    EXPECT_FALSE(auto_tuner_pole_placement(0.2, 0.0, 0.85, 0.25, &Kp, &Kd));
}

TEST(AutoTuner, PolePlacementClampsNegativeKd) {
    double Kp, Kd;
    // 小 wn 使 Kd_raw 为负
    ASSERT_TRUE(auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.05, &Kp, &Kd));
    EXPECT_GE(Kd, 0.0);
}

TEST(AutoTuner, StabilityCheckAcceptsHealthy) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    double Kp, Kd;
    auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.25, &Kp, &Kd);
    EXPECT_TRUE(auto_tuner_stability_check(&t, 0.2, 8.0, Kp, Kd, 0.0));
}

TEST(AutoTuner, StabilityCheckRejectsLowZeta) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    // 极小 Kd → 低阻尼
    EXPECT_FALSE(auto_tuner_stability_check(&t, 0.2, 8.0, 1.0, 0.0, 0.0));
}

TEST(AutoTuner, StabilityCheckRejectsHighWn) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    double Kp, Kd;
    auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.25, &Kp, &Kd);
    // 放大 Kp 使 wn 超限
    EXPECT_FALSE(auto_tuner_stability_check(&t, 0.2, 8.0, Kp * 10, Kd, 0.0));
}

// P4 整改：振荡检测器
TEST(AutoTuner, OscillationDetectorMeasuresAmplitude) {
    oscillation_detector_t det;
    oscillation_detector_init(&det);
    // 模拟 ±3° 振荡误差
    for (int k = 0; k < 200; ++k) {
        oscillation_detector_update(&det, 3.0 * std::sin(2 * M_PI * k / 50), 0.02);
    }
    EXPECT_NEAR(oscillation_detector_amplitude(&det), 6.0, 1.0);  // 峰-峰 ≈ 6°
}

TEST(AutoTuner, StabilityCheckRejectsOscillation) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    double Kp, Kd;
    auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.25, &Kp, &Kd);
    // 振荡幅值 8° > oscMax 5°
    EXPECT_FALSE(auto_tuner_stability_check(&t, 0.2, 8.0, Kp, Kd, 8.0));
}

// P2 整改：环形数组无堆分配（编译期容量）
// C 移植注：C 版无模板，容量固定 AUTO_TUNER_WIN_N（3000）——写满后再写 100 点
//           验证"满后不增长 + 最旧被覆盖"的回绕语义（对应原 16 容量版用例）
TEST(AutoTuner, RingBufferNoHeap) {
    auto_tuner_ring_buffer_t rb;
    auto_tuner_ring_buffer_clear(&rb);
    for (int i = 0; i < (int)AUTO_TUNER_WIN_N + 100; ++i)
        auto_tuner_ring_buffer_push(&rb, static_cast<double>(i));
    EXPECT_EQ(auto_tuner_ring_buffer_size(&rb), (size_t)AUTO_TUNER_WIN_N);  // 满后不增长
    // 最旧应是 100，最新应是 AUTO_TUNER_WIN_N + 99
    EXPECT_DOUBLE_EQ(auto_tuner_ring_buffer_at(&rb, 0), 100.0);
    EXPECT_DOUBLE_EQ(auto_tuner_ring_buffer_at(&rb, AUTO_TUNER_WIN_N - 1),
                     static_cast<double>(AUTO_TUNER_WIN_N + 99));
}

// P11 整改：oscillation_detector_reset 清空历史峰，不泄漏进下一窗口
TEST(AutoTuner, OscillationDetectorResetClearsPeaks) {
    oscillation_detector_t det;
    oscillation_detector_init(&det);
    // 先制造 ±3° 振荡，积累历史峰
    for (int k = 0; k < 200; ++k) {
        oscillation_detector_update(&det, 3.0 * std::sin(2 * M_PI * k / 50), 0.02);
    }
    EXPECT_GT(oscillation_detector_amplitude(&det), 4.0);
    oscillation_detector_reset(&det);
    EXPECT_DOUBLE_EQ(oscillation_detector_amplitude(&det), 0.0);
    // 复位后先走负半周再过零：若上次正峰（≈3°）泄漏，幅值会被虚报为 ≈3-(-1)=4°
    for (int k = 0; k < 10; ++k) oscillation_detector_update(&det, -1.0, 0.02);
    oscillation_detector_update(&det, 0.5, 0.02);  // 过零结算：last_pos_peak_ 已清零 → pp = 0-(-1)=1
    EXPECT_DOUBLE_EQ(oscillation_detector_amplitude(&det), 1.0);
}

// 测试空洞#2 整改：振荡检测器保守衰减分支（pp < amp 时 0.9·amp+0.1·pp 平滑衰减）。
// 先大振荡后小振荡（相位连续）：amp 跨数百拍仍高于默认 oscMax=5（稳定门保持关闭），
// 再按 0.9/0.1 速率逐周期衰减。变异成 amp=pp（删除迟滞）会在首个小振荡周期
// 结算即掉到 ≈2°，被下面两组断言同时捕获（探针 /tmp/j_probe_decay 定标：
// 正确实现逐周期偏差 ≤0.0023，变异实现偏差 ≥4.3）。
TEST(AutoTuner, OscillationDetectorDecaysConservatively) {
    oscillation_detector_t det;
    oscillation_detector_init(&det);
    long beat = 0;
    // 200 拍 ±6°（周期 50 拍）建立峰-峰 ≈12°
    for (int k = 0; k < 200; ++k, ++beat)
        oscillation_detector_update(&det, 6.0 * std::sin(2.0 * M_PI * beat / 50.0), 0.02);
    ASSERT_NEAR(oscillation_detector_amplitude(&det), 12.0, 0.5);
    // 过渡期：首个小振荡周期仍带着大振荡历史峰结算（pp≈12°），amp 基本不动
    for (int k = 0; k < 50; ++k, ++beat)
        oscillation_detector_update(&det, 1.0 * std::sin(2.0 * M_PI * beat / 50.0), 0.02);
    double expected = oscillation_detector_amplitude(&det);
    ASSERT_GT(expected, 8.0);
    // 8 个小振荡周期（400 拍）：每周期结算 pp≈2° < amp → 0.9·amp+0.1·pp 衰减
    for (int period = 0; period < 8; ++period) {
        for (int k = 0; k < 50; ++k, ++beat)
            oscillation_detector_update(&det, 1.0 * std::sin(2.0 * M_PI * beat / 50.0), 0.02);
        expected = 0.9 * expected + 0.1 * 2.0;
        const double amp = oscillation_detector_amplitude(&det);
        EXPECT_NEAR(amp, expected, 0.05) << "period " << period;
        EXPECT_GT(amp, 5.0) << "period " << period;  // 跨 400 拍仍高于 oscMax
    }
}

// ---- 以下为 R1 改写的行为测试（tick/establish_baseline 驱动） ----

// P11 整改：ESC 扰动载波真实叠加到输出增益（原 escDither 单元测试的 tick 版）
TEST(AutoTuner, EscDitherModulatesGains) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.escFreq = 2.0 * M_PI;  // 1 s 载波周期
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    // 基线未建立：调度增益原样直通（无载波）
    gain_command_t g = tickv(&t, mkInput(0, 0, 0, 10, 1.0, 2.0, neutralSnap()));
    EXPECT_DOUBLE_EQ(g.Kp, 1.0);
    EXPECT_DOUBLE_EQ(g.Kd, 2.0);
    // 建立基线 (1.6, 8.6)（K=0.2/T=8 的极点配置值）
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(0.2, 8.0)));
    // 完整载波周期内，输出增益应覆盖 ±escAmp 相对调制
    double mn = 1e9, mx = -1e9;
    for (int k = 0; k < 100; ++k) {  // 2 s = 2 个整周期
        g = tickv(&t, mkInput(0, 0, 0, 10, 0.0, 0.0, makeSnap(0.2, 8.0)));  // 基线已建立，使用有效适用模型检查完整载波
        mn = std::min(mn, g.Kp); mx = std::max(mx, g.Kp);
        EXPECT_NEAR(g.Kd, 8.6, p.escAmp * 8.6 + 1e-9);  // Kd 同样在 ±escAmp 内
    }
    EXPECT_NEAR(mx - mn, 2.0 * p.escAmp * 1.6, 0.02);
}

// P2/P11 整改：ESC 标准 HPF+解调+LPF 结构不发散，且逐窗更新幅值受约束
// （原 EscStepDoesNotDiverge 的 tick 版：断言打到窗口结算后的持久增益上）
TEST(AutoTuner, WindowSettleUpdateIsClamped) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;              // 500 拍窗口
    p.escFreq = 2.0 * M_PI / 5.0;    // 载波 5 s 周期，每窗 2 个整周期
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const id_snapshot_t snap = makeSnap(0.2, 8.0);
    ASSERT_TRUE(establishBaselineV(&t, snap));  // 基线 (1.6, 8.6)
    double KpB, KdB;  // 与 establishBaseline 内部同一计算，取精确值供回退断言
    ASSERT_TRUE(auto_tuner_pole_placement(0.2, 8.0, p.zeta, p.wn, &KpB, &KdB));
    double Kp = KpB, Kd = KdB;
    // 累积 10 个窗口的样本（误差渐增）；逐窗校验：
    //   ESC 更新受 clampUpdate 约束（≤ max(|old|·frac, absMin)），
    //   或被稳定门拒绝时 revert 跳回基线（安全机制，幅值不受梯度钳制）
    for (int w = 0; w < 10; ++w) {
        for (int k = 0; k < 500; ++k) {
            const double e = 1.0 + 0.1 * k;
            tickv(&t, mkInput(0.0, -e, 5.0, 10.0, 0.0, 0.0, snap));  // e = ar_angle_diff_deg(0, -e)
        }
        const gain_command_t cg = auto_tuner_current_gains(&t);
        const double KpNow = cg.Kp, KdNow = cg.Kd;
        EXPECT_TRUE(std::isfinite(KpNow));
        EXPECT_TRUE(std::isfinite(KdNow));
        const bool clamped =
            std::abs(KpNow - Kp) <= std::max(std::abs(Kp) * p.maxUpdateFrac, p.absMinUpdate) + 1e-12 &&
            std::abs(KdNow - Kd) <= std::max(std::abs(Kd) * p.maxUpdateFrac, p.absMinUpdate) + 1e-12;
        const bool reverted =
            std::abs(KpNow - KpB) <= 1e-9 && std::abs(KdNow - KdB) <= 1e-9;
        EXPECT_TRUE(clamped || reverted)
            << "Kp " << Kp << "→" << KpNow << ", Kd " << Kd << "→" << KdNow;
        Kp = KpNow; Kd = KdNow;
    }
}

// P11 整改：端到端证明调参器真的在调——Nomoto 对象 + 偏低 Kp，
//           若干窗口后 Kp 应向增大（性能改善）方向移动且窗口成本下降。
//           R1 版：整闭环经 tick 驱动（生产拍序），舵角反馈用上拍 PD 输出。
TEST(AutoTuner, EscTunesKpTowardOptimum) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 60.0;
    p.escFreq = 2.0 * M_PI / 60.0;  // 每窗 1 个载波周期（慢于闭环响应，拟稳态成立）
    p.escAmp = 0.10; p.escHPFtau = 30.0; p.escLPFtau = 10.0; p.escStep = 0.02;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    // 故意偏低的起点基线 (0.15, 0.5)：快照取 K=40/31, T=150/31 使极点配置恰好产出之
    const id_snapshot_t snap = makeSnap(40.0 / 31.0, 150.0 / 31.0);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    pd_controller_params_t pp = pd_controller_default_params();
    pp.Kp = 0.15; pp.Kd = 0.5; pp.dt = 0.02; pp.deadzone = 0.0;
    pp.ddMax = 100.0; pp.quant = 0.01;
    pd_controller_t pd;
    pd_controller_init_params(&pd, &pp);
    const double K = 0.5, T = 2.0, dt = 0.02;
    double heading = 0.0, rate = 0.0, deltaPrev = 0.0;
    double Jfirst = 0.0, Jlast = 0.0;
    const int winBeats = static_cast<int>(p.windowSec / dt);
    for (int w = 0; w < 8; ++w) {
        for (int k = 0; k < winBeats; ++k) {
            const double tt = k * dt;
            const double ref = 20.0 * std::sin(2.0 * M_PI * tt / 30.0);  // 窗口整数倍周期
            // 生产拍序：tick（用上拍舵角反馈）→ 应用增益 → PD → 对象
            const gain_command_t g = tickv(&t, mkInput(ref, heading, deltaPrev, 10.0, 0.0, 0.0, snap));
            pd_controller_set_gains(&pd, g.Kp, g.Kd);
            const double delta = pd_controller_update(&pd, ref, heading);
            rate = (K * delta * dt + T * rate) / (T + dt);  // Nomoto 一阶：T·ṙ+r=K·δ
            heading += rate * dt;
            deltaPrev = delta;
            if (k == winBeats - 2) {  // 窗末结算前一拍读 J（结算后窗口清零）
                const double J = auto_tuner_compute_j(&t);
                if (w == 0) Jfirst = J;
                Jlast = J;
            }
        }
    }
    const double KpEnd = auto_tuner_current_gains(&t).Kp;
    EXPECT_GT(KpEnd, 0.15 + 0.03);  // 向改善方向（增大）移动
    EXPECT_LT(Jlast, Jfirst);       // 窗口成本下降
}

// P11 整改：Kd 被钳到 0 后 clampUpdate 的绝对下限允许 ESC 继续调整
TEST(AutoTuner, EscUpdateUnsticksFromZeroKd) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;
    p.escFreq = 2.0 * M_PI / 2.5;  // 2.5 s 载波周期，每窗 4 个整周期
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    // 基线 (1.0, 0.0)：快照 K=2/17, T=50/17 使极点配置恰好产出
    const id_snapshot_t snap = makeSnap(2.0 / 17.0, 50.0 / 17.0);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    // 注入与 Kd 载波（cos）负相关的成本序列 → 梯度指向增大 Kd
    // （phase 与内部载波同步：基线建立后每拍推进 escFreq·dt）
    long beat = 0;
    for (int w = 0; w < 3; ++w) {
        for (int k = 0; k < 500; ++k, ++beat) {
            const double phase = std::fmod(beat * p.escFreq * p.dt, 2.0 * M_PI);
            const double e = 5.0 - 3.0 * std::cos(phase);
            tickv(&t, mkInput(0.0, -e, 0.0, 10.0, 0.0, 0.0, snap));
        }
        EXPECT_TRUE(std::isfinite(auto_tuner_current_gains(&t).Kd));
    }
    const double KdEnd = auto_tuner_current_gains(&t).Kd;
    EXPECT_GT(KdEnd, 0.0);  // 从 0 解锁
    // 且每窗移动不超过绝对下限（梯度大时钳到 absMinUpdate）
    EXPECT_LE(KdEnd, 3.0 * p.absMinUpdate + 1e-12);
}

// §3.10.7：窗口结算的回退与接受（原 RevertRestoresBaseline 的行为版）
TEST(AutoTuner, SettleRevertsToBaselineWhenEstimateInvalid) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;
    p.escFreq = 2.0 * M_PI / 2.5;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(0.2, 8.0)));  // 基线 (1.6, 8.6)
    // 注入与 Kd 载波负相关的成本使梯度非零；快照无效（valid=false）→
    // 窗口结算无法通过稳定门 → revert 回基线
    for (int k = 0; k < 500; ++k) {
        const double phase = std::fmod(k * p.escFreq * p.dt, 2.0 * M_PI);
        const double e = 5.0 - 3.0 * std::cos(phase);
        tickv(&t, mkInput(0.0, -e, 0.0, 10.0, 0.0, 0.0, neutralSnap()));
    }
    const gain_command_t cg = auto_tuner_current_gains(&t);
    EXPECT_NEAR(cg.Kp, 1.6, 1e-9);
    EXPECT_NEAR(cg.Kd, 8.6, 1e-9);
}

TEST(AutoTuner, SettleAcceptsUpdateWhenEstimateHealthy) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;
    p.escFreq = 2.0 * M_PI / 2.5;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const id_snapshot_t snap = makeSnap(0.2, 8.0);
    ASSERT_TRUE(establishBaselineV(&t, snap));  // 基线 (1.6, 8.6)
    // 同样的激励但快照健康 → 结算被接受：Kd 按 ESC 梯度上移（有界）
    tickv(&t, mkInput(0, 0, 0, 10, 0, 0, snap));  // 首拍施加载波，不计响应
    for (int k = 0; k < 500; ++k) {
        const double phase = std::fmod(k * p.escFreq * p.dt, 2.0 * M_PI);
        const double e = 5.0 - 3.0 * std::cos(phase);
        tickv(&t, mkInput(0.0, -e, 0.0, 10.0, 0.0, 0.0, snap));
    }
    const gain_command_t cg = auto_tuner_current_gains(&t);
    EXPECT_EQ(t.settled_windows_, 1u);
    EXPECT_EQ(t.accepted_windows_, 1u);
    EXPECT_GT(cg.Kd, 8.6);  // cos 负相关成本 → Kd 上移
    EXPECT_LE(cg.Kd, 8.6 + std::max(8.6 * p.maxUpdateFrac, p.absMinUpdate) + 1e-12);
    EXPECT_TRUE(std::isfinite(cg.Kp));
}

// P12 整改：显式重基线清零 ESC 积分/解调/窗口样本——旧梯度不得施加到新基线
// （原 RebaseEscClearsIntegratorState 的行为版：重锚经 establishBaseline 触发）
TEST(AutoTuner, RebaselineClearsIntegratorState) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;
    p.escFreq = 2.0 * M_PI / 2.5;  // 2.5 s 载波，每窗 4 个整周期
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(0.2, 8.0)));   // 基线 A (1.6, 8.6)
    // 半个窗口的 cos 负相关成本 → 解调累积非零（未结算）
    for (int k = 0; k < 250; ++k) {
        const double phase = std::fmod(k * p.escFreq * p.dt, 2.0 * M_PI);
        tickv(&t, mkInput(0.0, -(5.0 - 3.0 * std::cos(phase)), 0.0, 10.0, 0.0, 0.0, neutralSnap()));
    }
    // 显式重基线 B：窗口样本与解调累积必须作废
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(0.5, 3.0)));
    EXPECT_DOUBLE_EQ(auto_tuner_compute_j(&t), 0.0);  // 旧窗口成本围绕旧增益测得，不得保留
    double KpB, KdB;  // 与 establishBaseline 内部同一计算，取精确值（避免字面量 ULP 差）
    ASSERT_TRUE(auto_tuner_pole_placement(0.5, 3.0, p.zeta, p.wn, &KpB, &KdB));
    // 重锚后跑满一个零成本窗口并结算：若旧解调累积残留，结算会再次施加它
    for (int k = 0; k < 500; ++k) {
        tickv(&t, mkInput(0.0, 0.0, 0.0, 10.0, 0.0, 0.0, neutralSnap()));
    }
    const gain_command_t cg = auto_tuner_current_gains(&t);
    EXPECT_DOUBLE_EQ(cg.Kp, KpB);
    EXPECT_DOUBLE_EQ(cg.Kd, KdB);
}

TEST(AutoTuner, FirstBaselineCannotUsePreCarrierMeasurements) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    for (int i = 0; i < 2999; ++i)
        tickv(&t, mkInput(0, -10, 0, 10, 1, .5, neutralSnap()));
    EXPECT_EQ(t.window_sample_count_, 0u);
    EXPECT_EQ(t.demod_count_, 0u);
    const auto g = tickv(&t, mkInput(0, -10, 0, 10, 1, .5, makeSnap(.2, 8)));
    ASSERT_TRUE(g.valid);
    EXPECT_NEAR(t.cur_kp_, 1.6, 1e-12);
    EXPECT_NEAR(t.cur_kd_, 8.6, 1e-12);
    EXPECT_EQ(t.settled_windows_, 0u);
    EXPECT_EQ(t.window_sample_count_, 0u);
    EXPECT_DOUBLE_EQ(t.grad_kp_, 0.0);
    EXPECT_DOUBLE_EQ(t.grad_kd_, 0.0);
    EXPECT_TRUE(t.carrier_applied_);
}

TEST(AutoTuner, DemodulationUsesActuallyAppliedPreviousPhase) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.escFreq = 25.0;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const auto snap = makeSnap(.2, 8);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    tickv(&t, mkInput(0, 0, 0, 10, 1, .5, snap));
    EXPECT_NEAR(t.esc_phase_, .5, 1e-12);
    EXPECT_DOUBLE_EQ(t.applied_phase_, 0.0);
    tickv(&t, mkInput(0, -1, 2, 10, 1, .5, snap));
    // 第二拍测量来自 phase=0 的输出区间，不能错用下一拍 phase=.5。
    EXPECT_EQ(t.demod_count_, 1u);
    EXPECT_DOUBLE_EQ(t.demod_kp_sum_, 0.0);
    EXPECT_GT(t.demod_kd_sum_, 0.0);
}

TEST(AutoTuner, Full128SecondWindowKeepsAll6400Samples) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 128;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const auto snap = makeSnap(.2, 8);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    tickv(&t, mkInput(0, -1, 0, 10, 1, .5, snap));
    for (int i = 0; i < 6399; ++i) tickv(&t, mkInput(0, -1, 0, 10, 1, .5, snap));
    EXPECT_EQ(t.window_sample_count_, 6399u);
    EXPECT_EQ(t.window_err_.size_, 3000u);
    EXPECT_EQ(t.settled_windows_, 0u);
    tickv(&t, mkInput(0, -1, 0, 10, 1, .5, snap));
    EXPECT_EQ(t.settled_windows_, 1u);
    EXPECT_EQ(t.accepted_windows_ + t.reverted_windows_, 1u);
    EXPECT_EQ(t.last_window_samples_, 6400u);
    EXPECT_NEAR(t.last_window_sec_, 128, 1e-8);
    EXPECT_NEAR(t.last_j_, 8190.72, 1e-6);
    EXPECT_EQ(t.window_sample_count_, 0u);
    EXPECT_DOUBLE_EQ(auto_tuner_compute_j(&t), 0.0);
}

TEST(AutoTuner, VariablePeriodsUseElapsedWindowTimeAndCost) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = .95;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const auto snap = makeSnap(.2, 8);
    auto in = mkInput(0, -1, 0, 10, 1, .5, snap);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    tickv(&t, in);
    double time = 0, expected = 0;
    for (double dt : {.13, .27, .17, .44}) {
        in.dt = dt;
        expected += time * dt;
        time += dt;
        ASSERT_TRUE(tickv(&t, in).valid);
    }
    EXPECT_EQ(t.settled_windows_, 1u);
    EXPECT_EQ(t.last_window_samples_, 4u);
    EXPECT_NEAR(t.last_window_sec_, 1.01, 1e-12);
    EXPECT_NEAR(t.last_j_, expected, 1e-12);
    EXPECT_DOUBLE_EQ(t.window_elapsed_sec_, 0.0);
}

TEST(AutoTuner, FullCarrierEnvelopeFreezesAtBandwidthAndDampingBoundaries) {
    for (bool bandwidth : {false, true}) {
        auto_tuner_params_t p = auto_tuner_default_params();
        p.escFreq = 2 * M_PI;
        if (bandwidth) p.wn = p.wnMax;
        else { p.zeta = .61; p.escAmp = .2; }
        auto_tuner_t t;
        auto_tuner_init_params(&t, &p);
        const auto snap = makeSnap(.2, 8);
        ASSERT_TRUE(establishBaselineV(&t, snap));
        const auto center = auto_tuner_current_gains(&t);
        for (int i = 0; i < 200; ++i) {
            const auto g = tickv(&t, mkInput(0, 0, 0, 10, 1, .5, snap));
            EXPECT_TRUE(g.valid);
            EXPECT_TRUE(auto_tuner_stability_check(&t, .2, 8, g.Kp, g.Kd, 0));
            EXPECT_DOUBLE_EQ(g.Kp, center.Kp);
            EXPECT_DOUBLE_EQ(g.Kd, center.Kd);
            EXPECT_FALSE(t.esc_active_);
            EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_ENVELOPE);
        }
        EXPECT_EQ(t.settled_windows_, 0u);
        EXPECT_EQ(t.demod_count_, 0u);
    }
}

TEST(AutoTuner, AcceptedEnvelopeProtectsEntireCarrierPeriod) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.escFreq = 2 * M_PI;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const auto snap = makeSnap(.2, 8);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    for (int i = 0; i < 200; ++i) {
        const auto g = tickv(&t, mkInput(0, 0, 0, 10, 1, .5, snap));
        EXPECT_TRUE(g.valid);
        EXPECT_TRUE(t.esc_active_);
        EXPECT_TRUE(auto_tuner_stability_check(&t, .2, 8, g.Kp, g.Kd, 0));
    }
}

TEST(AutoTuner, HighSpeedDiscardsOldWindowAndResumesFresh) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    const auto snap = makeSnap(.2, 8);
    ASSERT_TRUE(establishBaselineV(&t, snap));
    for (int i = 0; i < 3000; ++i) tickv(&t, mkInput(0, -1, 0, 10, 1, .5, snap));
    ASSERT_EQ(t.window_sample_count_, 2999u);
    const auto center = auto_tuner_current_gains(&t);
    const double phase = t.esc_phase_;
    for (int i = 0; i < 3000; ++i) tickv(&t, mkInput(0, -10, 0, 20, 1, .5, snap));
    EXPECT_DOUBLE_EQ(t.esc_phase_, phase);
    EXPECT_EQ(t.window_sample_count_, 0u);
    EXPECT_EQ(t.demod_count_, 0u);
    EXPECT_EQ(t.settled_windows_, 0u);
    EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_HIGH_SPEED);
    tickv(&t, mkInput(0, 0, 0, 10, 1, .5, snap));
    EXPECT_EQ(t.settled_windows_, 0u);
    EXPECT_EQ(t.window_sample_count_, 0u);
    EXPECT_DOUBLE_EQ(t.cur_kp_, center.Kp);
    EXPECT_DOUBLE_EQ(t.cur_kd_, center.Kd);
}

TEST(AutoTuner, SuspendAndReferenceChangeClearOscillationHistory) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    for (int i = 0; i < 2000; ++i)
        tickv(&t, mkInput(0, -10 * std::sin(i * .1), 0, 10, 1, .5, neutralSnap()));
    ASSERT_GT(oscillation_detector_amplitude(&t.osc_detector_), 15.0);
    tickv(&t, mkInput(30, 30, 0, 10, 1, .5, neutralSnap()));
    EXPECT_DOUBLE_EQ(oscillation_detector_amplitude(&t.osc_detector_), 0.0);
    EXPECT_DOUBLE_EQ(t.ref_age_sec_, 0.0);
    for (int i = 0; i < 2000; ++i)
        tickv(&t, mkInput(30, 30 - 10 * std::sin(i * .1), 0, 10, 1, .5, neutralSnap()));
    ASSERT_GT(oscillation_detector_amplitude(&t.osc_detector_), 15.0);
    auto_tuner_suspend(&t);
    EXPECT_DOUBLE_EQ(oscillation_detector_amplitude(&t.osc_detector_), 0.0);
    EXPECT_DOUBLE_EQ(t.ref_age_sec_, 0.0);
    EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_SUSPENDED);
    // 挂起后零误差，不应再被旧峰挡住首次有效基线。
    const auto g = tickv(&t, mkInput(30, 30, 0, 10, 1, .5, makeSnap(.2, 8)));
    EXPECT_TRUE(g.valid);
    EXPECT_TRUE(t.baseline_established_);
}

TEST(AutoTuner, InvalidCurrentModelCannotCertifyOldBaseline) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(.2, 8)));
    auto changed = makeSnap(2.0, 1.0);
    changed.excited = false;  // 暂不重建基线，验证最终保护而非极点配置
    const auto g = tickv(&t, mkInput(0, 0, 0, 10, 100, 0, changed));
    EXPECT_FALSE(g.valid);
    EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_UNSAFE_CENTER);
    EXPECT_EQ(t.window_sample_count_, 0u);
}

TEST(AutoTuner, DisabledTuningDoesNotOverrideCalibratedScheduleUsingTransientEstimate) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.highSpeedDeactivateKn = -1;
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const auto g = tickv(&t, mkInput(0, 0, 0, 10, 7, 30, makeSnap(2.0, 1.0)));
    EXPECT_TRUE(g.valid);
    EXPECT_DOUBLE_EQ(g.Kp, 7);
    EXPECT_DOUBLE_EQ(g.Kd, 30);
    EXPECT_FALSE(t.enabled_);
    EXPECT_FALSE(t.esc_active_);
    EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_HIGH_SPEED);
}

// 排查发现1整改：默认窗长必须覆盖整数个默认载波周期——解调 Σ hpf_y·sin/cos
// 只在整周期窗上正交；旧默认 60 s 仅 0.477 个周期，ITAE 斜坡泄漏主导的伪梯度
// 每窗搬动 Kp ±2~3%（探针实测）。现默认 windowSec = 2π/escFreq（恰 1 周期）。
TEST(AutoTuner, DefaultWindowCoversIntegerCarrierPeriods) {
    const auto_tuner_params_t p = auto_tuner_default_params();
    const double cycles = p.escFreq * p.windowSec / (2.0 * M_PI);
    EXPECT_GE(cycles, 1.0);
    EXPECT_NEAR(cycles, std::round(cycles), 1e-9);
    EXPECT_DOUBLE_EQ(p.windowSec, 2.0 * M_PI / p.escFreq);
}

// 测试空洞#4 整改：auto_tuner_enabled 直通断言（速度门控 ↔ enabled_）
TEST(AutoTuner, EnabledAccessorPassthrough) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    EXPECT_FALSE(auto_tuner_enabled(&t));  // 构造即停用
    tickv(&t, mkInput(0, 0, 0, 10, 1, .5, neutralSnap()));   // 10 kn ≤ 15 kn 门限
    EXPECT_TRUE(auto_tuner_enabled(&t));
    tickv(&t, mkInput(0, 0, 0, 20, 1, .5, neutralSnap()));   // 20 kn > 15 kn 去激活
    EXPECT_FALSE(auto_tuner_enabled(&t));
}

// 排查发现3整改：tick 每拍校验覆盖全部消费参数字段——腐败参数首拍确定性拒绝
// （旧清单遗漏半数字段：NaN absMinUpdate 静默解除 10% 钳制、负 escStep 变梯度
//   上升、NaN wU 隔拍拒帧、escHPFtau=0 让 HPF 恒零停摆、wn>wnMax 基线永不可建）
TEST(AutoTuner, TickRejectsCorruptConsumedParams) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    struct { const char* name; auto_tuner_params_t p; } cases[11];
    for (auto& c : cases) c.p = auto_tuner_default_params();
    cases[0].name = "escStep<0";         cases[0].p.escStep = -0.02;
    cases[1].name = "escStep=0";         cases[1].p.escStep = 0.0;
    cases[2].name = "absMinUpdate=NaN";  cases[2].p.absMinUpdate = nan;
    cases[3].name = "maxUpdateFrac=NaN"; cases[3].p.maxUpdateFrac = nan;
    cases[4].name = "wU=NaN";            cases[4].p.wU = nan;
    cases[5].name = "wDu=NaN";           cases[5].p.wDu = nan;
    cases[6].name = "escHPFtau=0";       cases[6].p.escHPFtau = 0.0;
    cases[7].name = "wn>wnMax";          cases[7].p.wnMax = 0.1;
    cases[8].name = "oscMax=NaN";        cases[8].p.oscMax = nan;
    cases[9].name = "zeta=NaN";          cases[9].p.zeta = nan;
    cases[10].name = "highSpeedKn=NaN";  cases[10].p.highSpeedDeactivateKn = nan;
    for (auto& c : cases) {
        auto_tuner_t t;
        auto_tuner_init_params(&t, &c.p);
        const gain_command_t g = tickv(&t, mkInput(0, -1, 0, 10, 1, .5, makeSnap(.2, 8)));
        EXPECT_FALSE(g.valid) << c.name;
        EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_INVALID_INPUT) << c.name;  // 空洞#6：精确原因
    }
    // 对照：默认参数放行；输入侧 NaN 同样精确拒绝
    auto_tuner_t ok;
    auto_tuner_init(&ok);
    EXPECT_TRUE(tickv(&ok, mkInput(0, -1, 0, 10, 1, .5, makeSnap(.2, 8))).valid);
    const gain_command_t g = tickv(&ok, mkInput(0, nan, 0, 10, 1, .5, makeSnap(.2, 8)));
    EXPECT_FALSE(g.valid);
    EXPECT_EQ(ok.freeze_reason_, ESC_FROZEN_INVALID_INPUT);
}

// 空洞#6 整改：ESC_FROZEN_NO_MODEL 精确断言——基线已建立但快照无效只冻结 ESC，
// 输出保持有效（调度/当前增益不被否决）
TEST(AutoTuner, FreezeReasonNoModelWhenSnapshotInvalid) {
    auto_tuner_t t;
    auto_tuner_init(&t);
    ASSERT_TRUE(establishBaselineV(&t, makeSnap(.2, 8)));
    const gain_command_t g = tickv(&t, mkInput(0, 0, 0, 10, 1, .5, neutralSnap()));
    EXPECT_TRUE(g.valid);
    EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_NO_MODEL);
    EXPECT_FALSE(t.esc_active_);
}

// 空洞#6 整改：ESC_FROZEN_DISABLED 精确断言——载波幅值/频率为 0 时 ESC 停用
TEST(AutoTuner, FreezeReasonDisabledWhenCarrierOff) {
    for (bool ampOff : {true, false}) {
        auto_tuner_params_t p = auto_tuner_default_params();
        if (ampOff) p.escAmp = 0.0; else p.escFreq = 0.0;
        auto_tuner_t t;
        auto_tuner_init_params(&t, &p);
        ASSERT_TRUE(establishBaselineV(&t, makeSnap(.2, 8)));
        const gain_command_t g = tickv(&t, mkInput(0, 0, 0, 10, 1, .5, makeSnap(.2, 8)));
        EXPECT_TRUE(g.valid) << "ampOff=" << ampOff;
        EXPECT_EQ(t.freeze_reason_, ESC_FROZEN_DISABLED) << "ampOff=" << ampOff;
        EXPECT_FALSE(t.esc_active_);
    }
}

// 排查发现2整改：振荡超阈不再对全部候选同值否决（旧实现输出整体 invalid、
// 回退不可达），而是确定性回退基线 + 冻结 ESC（ESC_FROZEN_OSCILLATION），
// 输出保持有效；振荡按 0.9/0.1 保守衰减跌破 oscMax 后 ESC 自行恢复。
// 旧头文件探针实测：本场景振荡阶段 8999/8999 拍 g.valid=false（修复后 0 拍）。
TEST(AutoTuner, OscillationFallbackRevertsToBaselineAndKeepsOutputValid) {
    auto_tuner_params_t p = auto_tuner_default_params();
    p.windowSec = 10.0;
    p.escFreq = 2.0 * M_PI / 2.5;  // 2.5 s 载波，每窗 4 个整周期
    auto_tuner_t t;
    auto_tuner_init_params(&t, &p);
    const id_snapshot_t snap = makeSnap(.2, 8);
    ASSERT_TRUE(establishBaselineV(&t, snap));  // 基线 (1.6, 8.6)
    const double KpB = t.baseline_kp_, KdB = t.baseline_kd_;
    tickv(&t, mkInput(0, 0, 0, 10, 0, 0, snap));  // 首拍施加载波，不计响应
    // cos 负相关成本 → 结算被接受、Kd 上移（证明 ESC 此前真的在调，回退有可观察差）
    for (int k = 0; k < 500; ++k) {
        const double phase = std::fmod(k * p.escFreq * p.dt, 2.0 * M_PI);
        tickv(&t, mkInput(0.0, -(5.0 - 3.0 * std::cos(phase)), 0.0, 10.0, 0.0, 0.0, snap));
    }
    ASSERT_GT(auto_tuner_current_gains(&t).Kd, KdB);
    // e=0 跑满 30 s 参考稳定门限，振荡检测开始喂入
    for (int k = 0; k < 1000; ++k) tickv(&t, mkInput(0, 0, 0, 10, 0, 0, snap));
    // ±6° 振荡（峰-峰 ≈12° > oscMax=5）：每一拍输出都必须保持有效
    bool frozen = false;
    for (int k = 0; k < 300; ++k) {
        const gain_command_t g =
            tickv(&t, mkInput(0, -6.0 * std::sin(2.0 * M_PI * k / 50.0), 0, 10, 0, 0, snap));
        EXPECT_TRUE(g.valid) << "k=" << k;
        if (!frozen && t.freeze_reason_ == ESC_FROZEN_OSCILLATION) {
            frozen = true;
            EXPECT_GT(oscillation_detector_amplitude(&t.osc_detector_), p.oscMax);
            EXPECT_DOUBLE_EQ(t.cur_kp_, KpB);  // 精确回退基线（非"停在 ESC 试出界的位置"）
            EXPECT_DOUBLE_EQ(t.cur_kd_, KdB);
            EXPECT_FALSE(t.esc_active_);
            EXPECT_EQ(t.window_sample_count_, 0u);
        }
    }
    ASSERT_TRUE(frozen);
    // ±1° 小振荡：amp 按 0.9/0.1 保守衰减，跌破 oscMax 后 ESC 恢复
    for (int k = 0; k < 1000; ++k) {
        const gain_command_t g =
            tickv(&t, mkInput(0, -1.0 * std::sin(2.0 * M_PI * k / 50.0), 0, 10, 0, 0, snap));
        EXPECT_TRUE(g.valid) << "k=" << k;
    }
    EXPECT_LT(oscillation_detector_amplitude(&t.osc_detector_), p.oscMax);
    EXPECT_TRUE(t.esc_active_);
    EXPECT_EQ(t.freeze_reason_, ESC_FREEZE_NONE);
}
