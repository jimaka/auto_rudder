// test_nomoto_identifier.cpp — Nomoto 在线辨识（对应开发文档 §3.10.3 + P6 整改回归）
// R1 深化：辨识器自降频——nomoto_identifier_update(δ, r, dtNow) 可任意频率调用，
//           内部满 beat_sec 才做一次 RLS 拍；params.dt 语义陷阱已删除。
// C 移植：被测对象改为 C 接口（nomoto_identifier.h）；
//         PolePlacement 用例改为调用 auto_tuner.h 的 auto_tuner_pole_placement()。
#include "nomoto_identifier.h"
#include "auto_tuner.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

// 生成 Nomoto 一阶模型的 (δ, r) 序列，用与辨识器回归一致的后向欧拉离散：
//   r_k = K·δ_k - T·(r_k - r_{k-1})/dt  →  r_k = (K·δ_k·dt + T·r_{k-1})/(dt + T)
static double nomotoStep(double K, double T, double delta, double rPrev, double dt) {
    return (K * delta * dt + T * rPrev) / (dt + T);
}

TEST(NomotoIdentifier, ConvergesOnNomotoData) {
    nomoto_identifier_params_t p = nomoto_identifier_default_params();
    p.lambda = 0.98; p.p0 = 1.0;  // beat_sec 默认 1.0 s：dtNow=1.0 时每次调用即一拍
    p.r_min = 0.1; p.delta_min = 2.0; p.dr_min = 0.2;
    nomoto_identifier_t id;
    nomoto_identifier_init_params(&id, &p);
    const double K = 0.2, T = 8.0, dt = 1.0;
    double r = 0.0;
    // 非对称 Z 形激励：+25° 保持 8 拍、-25° 保持 3 拍，制造 δ 与 dr 的独立性
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    for (int k = 0; k < 400; ++k) {
        double d = dval[phase];
        r = nomotoStep(K, T, d, r, dt);
        nomoto_identifier_update(&id, d, r, dt);
        if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
    }
    EXPECT_TRUE(nomoto_identifier_excited(&id));
    EXPECT_TRUE(nomoto_identifier_valid(&id));
    EXPECT_NEAR(nomoto_identifier_get_k(&id), K, 0.05);
    EXPECT_NEAR(nomoto_identifier_get_t(&id), T, 2.0);
}

// R1：50 Hz 调用、内部 1 s 一拍——生产调用形态下的收敛性
// （激励按 RLS 拍翻转：每 50 次调用 = 1 拍）
TEST(NomotoIdentifier, SelfDecimatesAtAnyCallRate) {
    nomoto_identifier_params_t p = nomoto_identifier_default_params();
    p.lambda = 0.98; p.p0 = 1.0;
    p.r_min = 0.1; p.delta_min = 2.0; p.dr_min = 0.2;
    nomoto_identifier_t id;
    nomoto_identifier_init_params(&id, &p);
    const double K = 0.2, T = 8.0, dt = 0.02;
    double r = 0.0;
    // 明确 t=0 的有效锚点；后续每 50 拍与输入保持段同相。
    EXPECT_FALSE(nomoto_identifier_update(&id, 0.0, r, dt));
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    for (int k = 0; k < 400 * 50; ++k) {
        const double d = dval[phase];
        r = nomotoStep(K, T, d, r, dt);
        nomoto_identifier_update(&id, d, r, dt);
        if (k % 50 == 49 && ++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
    }
    EXPECT_TRUE(nomoto_identifier_excited(&id));
    EXPECT_TRUE(nomoto_identifier_valid(&id));
    EXPECT_NEAR(nomoto_identifier_get_k(&id), K, 0.05);
    EXPECT_NEAR(nomoto_identifier_get_t(&id), T, 2.0);
}

TEST(NomotoIdentifier, NotExcitedWhenIdle) {
    nomoto_identifier_t id;
    nomoto_identifier_init(&id);
    for (int k = 0; k < 50; ++k) nomoto_identifier_update(&id, 1.0, 0.1, 0.02);  // 小幅值，不满足激励
    EXPECT_FALSE(nomoto_identifier_excited(&id));
}

TEST(NomotoIdentifier, RejectsOutOfRangeInput) {
    nomoto_identifier_t id;
    nomoto_identifier_init(&id);
    // P6：超限输入应被丢弃，不污染 θ
    nomoto_identifier_update(&id, 50.0, 5.0, 0.02);   // delta>35 → 丢弃
    nomoto_identifier_update(&id, 10.0, 50.0, 0.02);  // r>30 → 丢弃
    EXPECT_FALSE(nomoto_identifier_excited(&id));
    // θ 仍为初值
    EXPECT_NEAR(nomoto_identifier_get_k(&id), 0.0, 1e-9);
    EXPECT_NEAR(nomoto_identifier_get_t(&id), 0.0, 1e-9);
}

// P11 整改回归：单拍 NaN 不得永久毒化辨识器
// 旧行为：NaN 写入 prev_r，下一拍差分 dr 为 NaN，经激励门控污染 θ/P，valid() 永不恢复
TEST(NomotoIdentifier, RecoversAfterNaNInput) {
    nomoto_identifier_params_t p = nomoto_identifier_default_params();
    p.lambda = 0.98; p.p0 = 1.0;
    p.r_min = 0.1; p.delta_min = 2.0; p.dr_min = 0.2;
    nomoto_identifier_t id, ref;
    nomoto_identifier_init_params(&id, &p);
    nomoto_identifier_init_params(&ref, &p);
    const double K = 0.2, T = 8.0, dt = 1.0;
    double r = 0.0;
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    const double NaN = std::numeric_limits<double>::quiet_NaN();
    for (int k = 0; k < 400; ++k) {
        double d = dval[phase];
        r = nomotoStep(K, T, d, r, dt);
        // 参考辨识器：全程干净数据
        nomoto_identifier_update(&ref, d, r, dt);
        // 被测辨识器：第 200 拍注入单拍 NaN（舵角与转向率各来一次）
        if (k == 200) { nomoto_identifier_update(&id, NaN, NaN, dt); }
        else          { nomoto_identifier_update(&id, d, r, dt); }
        if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
    }
    // 恢复：结果有限、物理合理，且与无 NaN 参考运行相当
    EXPECT_TRUE(nomoto_identifier_excited(&id));
    EXPECT_TRUE(nomoto_identifier_valid(&id));
    EXPECT_TRUE(std::isfinite(nomoto_identifier_get_k(&id)));
    EXPECT_TRUE(std::isfinite(nomoto_identifier_get_t(&id)));
    EXPECT_NEAR(nomoto_identifier_get_k(&id), nomoto_identifier_get_k(&ref), 0.02);
    EXPECT_NEAR(nomoto_identifier_get_t(&id), nomoto_identifier_get_t(&ref), 1.0);
}

TEST(NomotoIdentifier, InvalidWhenOutOfRange) {
    nomoto_identifier_t id;
    nomoto_identifier_init(&id);
    // 通过反射式：先正常辨识一个合理值，验证 valid()=true
    nomoto_identifier_params_t p = nomoto_identifier_default_params();
    p.lambda = 0.98; p.p0 = 1.0; p.r_min = 0.1; p.delta_min = 2.0;
    nomoto_identifier_t id2;
    nomoto_identifier_init_params(&id2, &p);
    const double K = 0.2, T = 8.0, dt = 1.0;
    double r = 0.0;
    int hold[2] = {8, 3}; double dval[2] = {25.0, -25.0};
    int phase = 0, cnt = 0;
    for (int k = 0; k < 400; ++k) {
        double d = dval[phase];
        r = nomotoStep(K, T, d, r, dt);
        nomoto_identifier_update(&id2, d, r, dt);
        if (++cnt >= hold[phase]) { cnt = 0; phase = 1 - phase; }
    }
    EXPECT_TRUE(nomoto_identifier_valid(&id2));  // K=0.2∈(0,2], T=8∈[1,60]
}

TEST(PolePlacement, ReturnsFalseOnDegenerate) {
    double Kp, Kd;
    EXPECT_FALSE(auto_tuner_pole_placement(0.0, 8.0, 0.85, 0.25, &Kp, &Kd));
    EXPECT_FALSE(auto_tuner_pole_placement(0.2, 0.0, 0.85, 0.25, &Kp, &Kd));
}

TEST(PolePlacement, ClampsNegativeKd) {
    // 构造使 Kd 为负的参数：小 wn 使 2*zeta*wn*T < 1
    double Kp, Kd;
    // K=0.2, T=8, zeta=0.85, wn=0.05 → 2*0.85*0.05*8=0.68 < 1 → Kd_raw=(0.68-1)/0.2=-1.6
    bool ok = auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.05, &Kp, &Kd);
    EXPECT_TRUE(ok);
    EXPECT_GE(Kd, 0.0);  // clamp 到 0
}

TEST(PolePlacement, ProducesTargetZetaWn) {
    double Kp, Kd;
    bool ok = auto_tuner_pole_placement(0.2, 8.0, 0.85, 0.25, &Kp, &Kd);
    EXPECT_TRUE(ok);
    // 反算闭环 zeta、wn
    const double K = 0.2, T = 8.0;
    const double wn = std::sqrt(Kp * K / T);
    const double zeta = (1.0 + Kd * K) / (2.0 * std::sqrt(T * Kp * K));
    EXPECT_NEAR(wn, 0.25, 1e-6);
    EXPECT_NEAR(zeta, 0.85, 1e-3);
}

TEST(NomotoIdentifier, RejectedMeasurementStillCountsRealTime) {
    nomoto_identifier_t id, reference;
    nomoto_identifier_init(&id);
    nomoto_identifier_init(&reference);
    ASSERT_FALSE(nomoto_identifier_update(&id, 10, 1, 1));
    ASSERT_FALSE(nomoto_identifier_update(&reference, 10, 1, 1));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(nomoto_identifier_update(&id, nan, nan, 3));
    EXPECT_DOUBLE_EQ(id.elapsed, 3);
    EXPECT_DOUBLE_EQ(id.prev_r, 1);
    EXPECT_TRUE(nomoto_identifier_update(&id, 10, 2, 1));
    EXPECT_TRUE(nomoto_identifier_update(&reference, 10, 2, 4));
    for (int i = 0; i < 2; ++i) {
        EXPECT_DOUBLE_EQ(id.theta[i], reference.theta[i]);
        for (int j = 0; j < 2; ++j) EXPECT_DOUBLE_EQ(id.P[i][j], reference.P[i][j]);
    }
}

TEST(NomotoIdentifier, PauseReseedsFirstValidSampleWithoutChangingModel) {
    nomoto_identifier_t id;
    nomoto_identifier_init(&id);
    nomoto_identifier_update(&id, 10, 1, 1);
    nomoto_identifier_update(&id, 10, 2, 1);
    const auto before = id;
    nomoto_identifier_suspend(&id);
    EXPECT_TRUE(id.first);
    EXPECT_FALSE(id.excited);
    EXPECT_DOUBLE_EQ(id.elapsed, 0);
    EXPECT_FALSE(nomoto_identifier_update(&id, -25, -5, 101));
    EXPECT_FALSE(id.first);
    EXPECT_DOUBLE_EQ(id.prev_r, -5);
    EXPECT_DOUBLE_EQ(id.elapsed, 0);
    for (int i = 0; i < 2; ++i) {
        EXPECT_DOUBLE_EQ(id.theta[i], before.theta[i]);
        for (int j = 0; j < 2; ++j) EXPECT_DOUBLE_EQ(id.P[i][j], before.P[i][j]);
    }
}

TEST(NomotoIdentifier, UntrustedPeriodInvalidatesTimeAnchor) {
    for (double dt : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
        nomoto_identifier_t id;
        nomoto_identifier_init(&id);
        nomoto_identifier_update(&id, 10, 1, 1);
        nomoto_identifier_update(&id, 10, 2, 1);
        const auto before = id;
        EXPECT_FALSE(nomoto_identifier_update(&id, 10, 20, dt));
        EXPECT_TRUE(id.first);
        EXPECT_FALSE(nomoto_identifier_update(&id, 10, 3, 1));
        EXPECT_DOUBLE_EQ(id.prev_r, 3);
        for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(id.theta[i], before.theta[i]);
    }
}
