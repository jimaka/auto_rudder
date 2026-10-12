// test_pd_controller.cpp — PD 航向控制器（对应开发文档 §3.6 + P1 整改回归）
#include "pd_controller.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

static pd_controller_params_t defaultParams() {
    pd_controller_params_t p;
    p.Kp = 1.0; p.Kd = 0.5;
    p.dMax = 35.0; p.ddMax = 10.0;
    p.deadzone = 0.3; p.tau = 0.2; p.quant = 0.1; p.dt = 0.02;
    return p;
}

TEST(PdController, CrossZeroError) {
    pd_controller_params_t p = defaultParams();
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    // ref=1, act=359 → e=+2，输出应为正（右舵）
    double out = pd_controller_update(&pd, 1.0, 359.0);
    EXPECT_GT(out, 0.0);
}

TEST(PdController, DeadzoneDecaysDerivativeHistoryBeforeExit) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_update(&pd, 10, 0);
    pd_controller_update(&pd, 20, 0);
    ASSERT_GT(pd.prev_deriv_, 1.0);
    for (int i = 0; i < 3000; ++i) pd_controller_update(&pd, 0, 0);
    EXPECT_NEAR(pd.prev_deriv_, 0, 1e-20);
    EXPECT_FALSE(pd.first_);
    pd_controller_update(&pd, .4, 0);
    EXPECT_NEAR(pd.prev_deriv_, (.4 / .02) * (.02 / .22), 1e-12);
}

TEST(PdController, ErrorBranchCrossingUsesShortestAngularDerivative) {
    for (double sign : {-1.0, 1.0}) {
        pd_controller_t pd;
        pd_controller_init(&pd);
        pd_controller_update(&pd, 0, sign * -179.9);
        pd_controller_update(&pd, 0, sign * 179.9);
        EXPECT_NEAR(pd.prev_deriv_, sign * 10.0 * (.02 / .22), 1e-10);
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
    }
}

TEST(PdController, FirstValidDeadzoneSampleSeedsDerivative) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_update(&pd, .1, 0);
    ASSERT_FALSE(pd.first_);
    pd_controller_update(&pd, .4, 0);
    EXPECT_NEAR(pd.prev_deriv_, (.3 / .02) * (.02 / .22), 1e-12);
}

TEST(PdController, DeadzoneOutputsZero) {
    pd_controller_params_t p = defaultParams();
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    double out = pd_controller_update(&pd, 100.0, 99.8);  // |e|=0.2 < 0.3
    EXPECT_DOUBLE_EQ(out, 0.0);
}

TEST(PdController, RudderSaturation) {
    pd_controller_params_t p = defaultParams();
    p.Kp = 10.0; p.ddMax = 2000.0;  // 抬高舵速以观察幅值饱和（单拍可达 35°）
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    double out = pd_controller_update(&pd, 170.0, 0.0);  // e=170
    EXPECT_NEAR(out, 35.0, 1e-9);  // 限幅到 ±35°
}

TEST(PdController, RateLimit) {
    pd_controller_params_t p = defaultParams();
    p.Kp = 10.0; p.ddMax = 10.0; p.dMax = 35.0;
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    double o0 = pd_controller_update(&pd, 30.0, 0.0);  // 首拍
    // 首拍 deriv=0，out = Kp*e = 300，限幅 35，再受舵速：prevOut=0 → +0.2
    EXPECT_NEAR(o0, 0.2, 1e-9);
    double o1 = pd_controller_update(&pd, 30.0, 0.0);
    EXPECT_NEAR(o1, 0.4, 1e-9);  // 再 +0.2
    EXPECT_LE(std::abs(o1 - o0), 0.2 + 1e-9);
}

TEST(PdController, FirstBeatNoDerivativeKick) {
    pd_controller_params_t p = defaultParams();
    p.Kp = 1.0; p.Kd = 100.0;  // 放大微分系数以暴露首拍冲击
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    double out = pd_controller_update(&pd, 30.0, 0.0);  // 首拍 deriv=0
    // 首拍无微分尖峰：out = Kp*e = 30，限幅 35，舵速 0.2 → 0.2
    EXPECT_NEAR(out, 0.2, 1e-9);
}

TEST(PdController, Quantization) {
    // 舵速限幅不得掩盖量化断言：ddMax 放大到单拍可达满幅（舵速限幅永不绑定），
    // ref 取非格点值，格点只能来自 pd_controller_saturate 的取整
    for (double ref : {5.03, -7.37, 12.34}) {
        pd_controller_params_t p = defaultParams();
        p.ddMax = 2000.0;  // 40°/拍 > dMax=35
        pd_controller_t pd;
        pd_controller_init_params(&pd, &p);
        ASSERT_GT(p.ddMax * p.dt, p.dMax);  // 确认舵速限幅不可能绑定
        const double expected = std::round(ref / 0.1) * 0.1;
        ASSERT_GT(std::abs(expected - ref), 1e-6);  // 输入本身非格点
        for (int i = 0; i < 10; ++i) {
            double out = pd_controller_update(&pd, ref, 0.0);
            double r = std::round(out / 0.1) * 0.1;
            EXPECT_NEAR(out, r, 1e-9) << "ref=" << ref << " beat " << i;
            EXPECT_NEAR(out, expected, 1e-9) << "ref=" << ref << " beat " << i;
        }
    }
}

TEST(PdController, LowpassAttenuation) {
    // 叠加 5 Hz 噪声，微分分量应显著衰减（> 80%）
    // 对比有滤波(tau=0.2)与无滤波(tau≈0)两种控制器的微分贡献
    pd_controller_params_t pf = defaultParams();
    pf.Kp = 0.0; pf.Kd = 1.0; pf.tau = 0.2; pf.ddMax = 1e6; pf.dMax = 1e6;
    pd_controller_params_t pu = pf; pu.tau = 1e-6;  // 几乎无滤波
    pd_controller_t pdf, pdu;
    pd_controller_init_params(&pdf, &pf);
    pd_controller_init_params(&pdu, &pu);
    double sumF = 0.0, sumU = 0.0;
    for (int k = 0; k < 200; ++k) {
        double e = 1.0 + 0.5 * std::sin(2 * M_PI * 5 * k * pf.dt);  // 5 Hz 噪声
        double of = pd_controller_update(&pdf, e, 0.0);   // Kp=0，out 即微分贡献
        double ou = pd_controller_update(&pdu, e, 0.0);
        sumF += std::abs(of);
        sumU += std::abs(ou);
    }
    // 滤波后微分贡献应 < 无滤波的 20%（衰减 > 80%）
    EXPECT_LT(sumF, 0.2 * sumU);
}

// P1 整改回归：setGains 不清状态
TEST(PdController, SetGainsPreservesState) {
    pd_controller_params_t p = defaultParams();
    p.Kp = 1.0; p.Kd = 0.0; p.ddMax = 1000.0; p.dMax = 100.0;  // 关闭微分与限幅干扰
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    (void)pd_controller_update(&pd, 10.0, 0.0);  // 建立历史
    // setGains 不应清空 prev_err_，下一拍微分应基于上一拍误差
    pd_controller_set_gains(&pd, 2.0, 0.5);
    (void)pd_controller_update(&pd, 10.0, 0.0);  // e 恒为 10，deriv 应为 0（e 未变）
    // 改用 Kd>0 + 变化 e 验证状态保留
    pd_controller_reset(&pd);
    (void)pd_controller_update(&pd, 10.0, 0.0);
    pd_controller_set_gains(&pd, 1.0, 1.0);
    double out2 = pd_controller_update(&pd, 11.0, 0.0);  // e 从 10→11，deriv=(1)/0.02=50（带低通）
    // 状态保留时 prev_err_=10，derivRaw=(11-10)/0.02=50；若被清 first_=true 则 deriv=0
    EXPECT_GT(out2, 1.0 * 11.0);  // 微分项有贡献
}

TEST(PdController, InitBaselinePreventsJump) {
    pd_controller_params_t p = defaultParams();
    p.dMax = 35.0; p.ddMax = 10.0;
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    pd_controller_init_baseline(&pd, 20.0);  // 当前舵角 20°
    double out = pd_controller_update(&pd, 0.0, 0.0);  // e=0，死区内
    // P11 整改：死区内目标 0 也经舵速限幅——从 20° 每拍最多回中 0.2°，而非瞬跳到 0
    EXPECT_NEAR(out, 19.8, 1e-9);
    // 退出死区时，舵速限幅基于回中后的基准（≈19.8）而非 0
    double out2 = pd_controller_update(&pd, 30.0, 0.0);
    EXPECT_LE(out2, 20.0 + 0.2 + 1e-9);  // 从 ~20 起最多 +0.2
    EXPECT_GT(out2, 19.0);               // 明确不是从 0 爬升
}

// P11 整改回归：进入死区不得绕过舵速限幅
TEST(PdController, DeadzoneExitRespectsRateLimit) {
    pd_controller_params_t p = defaultParams();
    p.Kp = 10.0; p.ddMax = 10.0; p.dMax = 35.0;  // ddMax*dt = 0.2°/拍
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    // 先把输出跑到大舵角（误差 30°，持续至限幅饱和）
    double prev = 0.0;
    for (int k = 0; k < 300; ++k) prev = pd_controller_update(&pd, 30.0, 0.0);
    EXPECT_NEAR(prev, 35.0, 1e-9);  // 已到正限幅
    // 误差突然进入死区：输出应经舵速限幅逐拍回中，|Δ| ≤ 0.2°/拍
    double out = prev;
    for (int k = 0; k < 300 && out != 0.0; ++k) {
        double next = pd_controller_update(&pd, 0.1, 0.0);  // |e|=0.1 < deadzone 0.3
        EXPECT_LE(std::abs(next - out), 0.2 + 1e-9)
            << "beat " << k << ": 死区回中跳变超限 " << out << " -> " << next;
        out = next;
    }
    EXPECT_DOUBLE_EQ(out, 0.0);  // 最终回到 0
}

// P11 整改回归：非法 dt / quant 防护
TEST(PdController, SetDtRejectsNonPositive) {
    pd_controller_params_t p = defaultParams();
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    pd_controller_set_dt(&pd, 0.0);
    EXPECT_DOUBLE_EQ(pd_controller_params(&pd)->dt, 0.02);  // 非法值被忽略
    pd_controller_set_dt(&pd, -1.0);
    EXPECT_DOUBLE_EQ(pd_controller_params(&pd)->dt, 0.02);
    pd_controller_set_dt(&pd, 0.01);
    EXPECT_DOUBLE_EQ(pd_controller_params(&pd)->dt, 0.01);  // 合法值生效
}

TEST(PdController, SetParamsClampsInvalidDtQuant) {
    pd_controller_params_t p = defaultParams();
    p.dt = 0.0;    // 旧行为：微分除零 → Inf
    p.quant = 0.0; // 旧行为：量化除零 → NaN
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    EXPECT_GT(pd_controller_params(&pd)->dt, 0.0);
    EXPECT_GT(pd_controller_params(&pd)->quant, 0.0);
    double out = pd_controller_update(&pd, 30.0, 0.0);
    EXPECT_TRUE(std::isfinite(out));
}

TEST(PdController, RejectsQuantizationThatCannotMoveWithinOneBeat) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_update(&pd, 30.0, 0.0);
    const pd_controller_t before = pd;
    pd_controller_params_t rejected = defaultParams();
    rejected.ddMax = 1.0;  // 0.02°/拍无法推进一个 0.1° 格点
    EXPECT_FALSE(pd_controller_try_set_params(&pd, &rejected));
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.p_.ddMax, before.p_.ddMax);
    EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
    EXPECT_DOUBLE_EQ(pd.prev_err_, before.prev_err_);
    EXPECT_DOUBLE_EQ(pd.prev_deriv_, before.prev_deriv_);
    EXPECT_EQ(pd.first_, before.first_);

    // void 兼容入口也不得装入已知会永久不动的配置。
    pd_controller_set_params(&pd, &rejected);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.p_.ddMax, before.p_.ddMax);
    EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
}

TEST(PdController, SmallValidQuantizationMakesProgressAtLowRate) {
    pd_controller_params_t p = defaultParams();
    p.ddMax = 1.0;
    p.quant = 0.01;
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    double previous = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const double out = pd_controller_update(&pd, 30.0, 0.0);
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
        EXPECT_LE(std::abs(out - previous), p.ddMax * p.dt + 1e-12);
        previous = out;
    }
    EXPECT_NEAR(previous, 20.0, 1e-10);
}

TEST(PdController, QuantizationRespectsFractionalRateLimitInBothPaths) {
    for (bool use_update : {false, true}) {
        for (double sign : {-1.0, 1.0}) {
            pd_controller_params_t p = defaultParams();
            p.ddMax = 8.0;  // 0.16°/拍，原实现舍入成 0.2°/拍
            pd_controller_t pd;
            pd_controller_init_params(&pd, &p);
            double previous = 0.0;
            for (int i = 0; i < 100; ++i) {
                const double out = use_update ? pd_controller_update(&pd, sign * 30.0, 0.0)
                                              : pd_controller_saturate(&pd, sign * 30.0);
                EXPECT_LE(std::abs(out - previous), 0.16 + 1e-12);
                EXPECT_NEAR(out, sign * (i + 1) * 0.1, 1e-10);
                previous = out;
            }
        }
    }
}

TEST(PdController, DefaultRateDoesNotLoseStepsAtFloatingPointBoundaries) {
    for (double sign : {-1.0, 1.0}) {
        pd_controller_t pd;
        pd_controller_init(&pd);
        for (int i = 0; i < 175; ++i) {
            const double out = pd_controller_saturate(&pd, sign * 35.0);
            EXPECT_NEAR(out, sign * (i + 1) * 0.2, 1e-12) << "beat " << i;
        }
        for (int i = 0; i < 350; ++i) {
            const double out = pd_controller_saturate(&pd, -sign * 35.0);
            EXPECT_NEAR(out, sign * (35.0 - (i + 1) * 0.2), 1e-12) << "reverse beat " << i;
        }
    }
}

TEST(PdController, NonGridAmplitudeLimitRoundsInward) {
    for (bool use_update : {false, true}) {
        for (double sign : {-1.0, 1.0}) {
            pd_controller_params_t p = defaultParams();
            p.dMax = 0.26;
            pd_controller_t pd;
            pd_controller_init_params(&pd, &p);
            for (int i = 0; i < 10; ++i) {
                const double out = use_update ? pd_controller_update(&pd, sign * 30.0, 0.0)
                                              : pd_controller_saturate(&pd, sign * 30.0);
                EXPECT_LE(std::abs(out), p.dMax);
                EXPECT_NEAR(out, sign * 0.2, 1e-12);
            }
        }
    }
}

TEST(PdController, NonGridMeasuredBaselineRespectsFirstBeatRate) {
    for (double baseline : {-34.99, -20.03, -0.07, 0.07, 20.03, 34.99}) {
        for (double request : {-35.0, 0.0, 35.0}) {
            pd_controller_t pd;
            pd_controller_init(&pd);
            pd_controller_init_baseline(&pd, baseline);
            const double out = pd_controller_saturate(&pd, request);
            EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
            EXPECT_LE(std::abs(out - baseline), 0.2 + 1e-12);
            EXPECT_LE(std::abs(out), 35.0 + 1e-12);
            EXPECT_NEAR(out, std::round(out / 0.1) * 0.1, 1e-12);
        }
    }
}

TEST(PdController, InfeasibleOutputIntervalIsReportedWithoutChangingHistory) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_init_baseline(&pd, 40.0);  // 超出幅值限制，单拍无法回到有效区间
    const pd_controller_t before = pd;
    EXPECT_DOUBLE_EQ(pd_controller_update(&pd, 30.0, 0.0), 40.0);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
    EXPECT_DOUBLE_EQ(pd.prev_err_, before.prev_err_);
    EXPECT_DOUBLE_EQ(pd.prev_deriv_, before.prev_deriv_);
    EXPECT_EQ(pd.first_, before.first_);
}

TEST(PdController, DynamicPeriodRejectsInfeasibleLimitAndPreservesState) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_update(&pd, 10.0, 0.0);
    pd_controller_update(&pd, 11.0, 0.0);
    const pd_controller_t before = pd;
    EXPECT_FALSE(pd_controller_try_set_dt(&pd, 0.005));
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.p_.dt, before.p_.dt);
    EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
    EXPECT_DOUBLE_EQ(pd.prev_err_, before.prev_err_);
    EXPECT_DOUBLE_EQ(pd.prev_deriv_, before.prev_deriv_);
    EXPECT_EQ(pd.first_, before.first_);
    EXPECT_TRUE(pd_controller_try_set_dt(&pd, 0.01));
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
    const double out = pd_controller_update(&pd, 11.0, 0.0);
    EXPECT_LE(std::abs(out - before.prev_out_), 0.1 + 1e-12);
}

TEST(PdController, StrictParameterApiRejectsInvalidNumbersWithoutResetting) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_update(&pd, 10.0, 0.0);
    const pd_controller_t before = pd;
    for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        pd_controller_params_t p = defaultParams();
        p.quant = invalid;
        EXPECT_FALSE(pd_controller_try_set_params(&pd, &p));
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
        EXPECT_DOUBLE_EQ(pd.p_.quant, before.p_.quant);
        EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
        EXPECT_FALSE(pd_controller_try_set_dt(&pd, invalid));
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
        EXPECT_DOUBLE_EQ(pd.p_.dt, before.p_.dt);
        EXPECT_DOUBLE_EQ(pd.prev_out_, before.prev_out_);
    }
}

TEST(PdController, InvalidConstructionFallsBackToInitializedDefaults) {
    pd_controller_params_t p = defaultParams();
    p.quant = std::numeric_limits<double>::quiet_NaN();
    pd_controller_t pd;
    pd_controller_init_params(&pd, &p);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
    EXPECT_DOUBLE_EQ(pd.p_.quant, defaultParams().quant);
    EXPECT_DOUBLE_EQ(pd.prev_out_, 0.0);
    EXPECT_TRUE(pd.first_);
    EXPECT_NEAR(pd_controller_update(&pd, 30.0, 0.0), 0.2, 1e-12);

    p = defaultParams();
    p.ddMax = 1.0;
    pd_controller_init_params(&pd, &p);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.p_.ddMax, defaultParams().ddMax);
    EXPECT_NEAR(pd_controller_update(&pd, 30.0, 0.0), 0.2, 1e-12);
}

TEST(PdController, LegacySettersCannotClampNegativeInfinityIntoValidParameters) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    const double previous = pd_controller_update(&pd, 30.0, 0.0);
    pd_controller_params_t p = defaultParams();
    p.dt = -std::numeric_limits<double>::infinity();
    p.quant = -std::numeric_limits<double>::infinity();
    pd_controller_set_params(&pd, &p);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
    EXPECT_DOUBLE_EQ(pd.prev_out_, previous);
    EXPECT_DOUBLE_EQ(pd.p_.dt, defaultParams().dt);
    EXPECT_DOUBLE_EQ(pd.p_.quant, defaultParams().quant);
    pd_controller_init_params(&pd, &p);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
    EXPECT_DOUBLE_EQ(pd.prev_out_, 0.0);
    EXPECT_DOUBLE_EQ(pd.p_.dt, defaultParams().dt);
    EXPECT_DOUBLE_EQ(pd.p_.quant, defaultParams().quant);
}

TEST(PdController, NonFiniteHeadingHoldsOutputAndRecoversWithoutDerivativeKick) {
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
        for (bool invalid_reference : {false, true}) {
            pd_controller_params_t p = defaultParams();
            p.Kd = 2.0;
            p.ddMax = 1e6;
            pd_controller_t pd;
            pd_controller_init_params(&pd, &p);
            pd_controller_update(&pd, 10.0, 0.0);
            const double previous = pd_controller_update(&pd, 11.0, 0.0);
            const double out = invalid_reference ? pd_controller_update(&pd, invalid, 0.0)
                                                 : pd_controller_update(&pd, 11.0, invalid);
            EXPECT_DOUBLE_EQ(out, previous);
            EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_INPUT);
            // 恢复后只产生比例项，不跨坏样本差分，也不残留旧滤波微分。
            EXPECT_NEAR(pd_controller_update(&pd, -10.0, 0.0), -10.0, 1e-12);
            EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
            for (int i = 0; i < 1000; ++i) {
                EXPECT_TRUE(std::isfinite(pd_controller_update(&pd, -10.0, 0.0)));
            }
        }
    }
}

TEST(PdController, NonFiniteBaselineAndOutputRequestCannotPoisonState) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    const double previous = pd_controller_update(&pd, 30.0, 0.0);
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
        pd_controller_init_baseline(&pd, invalid);
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_INPUT);
        EXPECT_DOUBLE_EQ(pd.prev_out_, previous);
        EXPECT_DOUBLE_EQ(pd_controller_saturate(&pd, invalid), previous);
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_INPUT);
        EXPECT_TRUE(std::isfinite(pd.prev_err_));
        EXPECT_TRUE(std::isfinite(pd.prev_deriv_));
    }
    EXPECT_NEAR(pd_controller_update(&pd, 30.0, 0.0), 0.4, 1e-12);
}

TEST(PdController, InvalidGainUpdatePreservesLastValidGains) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    pd_controller_set_gains(&pd, std::numeric_limits<double>::quiet_NaN(), 0.5);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
    EXPECT_DOUBLE_EQ(pd.p_.Kp, 1.0);
    EXPECT_DOUBLE_EQ(pd.p_.Kd, 0.5);
    pd_controller_set_gains(&pd, 1.0, std::numeric_limits<double>::infinity());
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INVALID_PARAMS);
    EXPECT_DOUBLE_EQ(pd.p_.Kd, 0.5);
    EXPECT_TRUE(std::isfinite(pd_controller_update(&pd, 10.0, 0.0)));
}

TEST(PdController, RejectsGridIndicesBeyondReliableIntegerPrecision) {
    pd_controller_t pd;
    pd_controller_init(&pd);
    const double previous = pd_controller_update(&pd, 10.0, 0.0);
    pd_controller_params_t p = defaultParams();
    p.dMax = std::numeric_limits<double>::max();
    p.quant = 1.0;
    p.dt = 1.0;
    EXPECT_FALSE(pd_controller_try_set_params(&pd, &p));
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.prev_out_, previous);
    EXPECT_DOUBLE_EQ(pd.p_.dMax, defaultParams().dMax);

    p.dMax = 1e-280;
    p.quant = 1e-300;
    p.ddMax = 1.6e-300;
    EXPECT_FALSE(pd_controller_try_set_params(&pd, &p));
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
    EXPECT_DOUBLE_EQ(pd.prev_out_, previous);
}

TEST(PdController, LargeNonGridBaselineCannotEnlargeRateTolerance) {
    pd_controller_params_t p = defaultParams();
    p.dMax = 1e15;
    p.quant = 1.0;
    p.dt = 1.0;
    p.ddMax = 1.1;
    for (double sign : {-1.0, 1.0}) {
        pd_controller_t pd;
        pd_controller_init(&pd);
        ASSERT_TRUE(pd_controller_try_set_params(&pd, &p));
        const double previous = sign * (5e14 + 0.5);
        pd_controller_init_baseline(&pd, previous);
        const double out = pd_controller_saturate(&pd, sign * p.dMax);
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
        EXPECT_LE(std::abs(out - previous), p.ddMax);
        EXPECT_GT(sign * (out - previous), 0.0);
    }
}

TEST(PdController, ExtremeFiniteScaleRemainsFiniteAndWithinLimits) {
    pd_controller_params_t p = defaultParams();
    p.dMax = std::numeric_limits<double>::max();
    p.quant = p.dMax / 16.0;
    p.ddMax = p.dMax / 8.0;
    p.dt = 1.0;
    pd_controller_t pd;
    pd_controller_init(&pd);
    ASSERT_TRUE(pd_controller_try_set_params(&pd, &p));
    double previous = 0.0;
    for (double request : {p.dMax, -p.dMax}) {
        for (int i = 0; i < 32; ++i) {
            const double out = pd_controller_saturate(&pd, request);
            EXPECT_TRUE(std::isfinite(out));
            EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
            EXPECT_LE(std::abs(out), p.dMax);
            EXPECT_LE(std::abs(out - previous), p.ddMax * (1.0 + 1e-12));
            previous = out;
        }
    }
}

TEST(PdController, NumericallyUnrepresentableRateStepIsDiagnosed) {
    pd_controller_params_t p = defaultParams();
    p.dMax = 1e14;
    p.quant = 0.1;
    p.ddMax = 0.1;
    p.dt = 1.0;
    pd_controller_t pd;
    pd_controller_init(&pd);
    ASSERT_TRUE(pd_controller_try_set_params(&pd, &p));
    pd_controller_init_baseline(&pd, 5e13);
    EXPECT_DOUBLE_EQ(pd_controller_saturate(&pd, p.dMax), 5e13);
    EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_INFEASIBLE_LIMITS);
}

TEST(PdController, SubnormalQuantizationRemainsFiniteAndMakesProgress) {
    pd_controller_params_t p = defaultParams();
    p.quant = std::numeric_limits<double>::denorm_min();
    p.dMax = 16.0 * p.quant;
    p.ddMax = 4.0 * p.quant;
    p.dt = 1.0;
    pd_controller_t pd;
    pd_controller_init(&pd);
    ASSERT_TRUE(pd_controller_try_set_params(&pd, &p));
    double previous = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double out = pd_controller_saturate(&pd, p.dMax);
        EXPECT_TRUE(std::isfinite(out));
        EXPECT_EQ(pd_controller_status(&pd), PD_CONTROLLER_OK);
        EXPECT_LE(std::abs(out - previous), p.ddMax);
        EXPECT_GT(out, previous);
        previous = out;
    }
    EXPECT_DOUBLE_EQ(previous, p.dMax);
}
