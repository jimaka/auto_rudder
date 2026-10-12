// test_gain_schedule.cpp — 增益调度（对应开发文档 §4.6 + P5 插值回归）
#include "gain_schedule.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

TEST(GainSchedule, NominalAtMidpoint) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    // [4,10) 段中点 m=7，海况 0 → 名义 Kp=1.5
    gain_schedule_query(&sched, 7.0, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 1.5, 1e-9);
    EXPECT_NEAR(Kd, 0.6, 1e-9);
}

TEST(GainSchedule, InvalidTableIsRejectedWithoutReplacingPreviousTable) {
    const double badValues[] = {std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity(), -1.0};
    double gain_point_t::* fields[] = {&gain_point_t::speed_min, &gain_point_t::speed_max,
                                      &gain_point_t::kp, &gain_point_t::kd};
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    const auto oldCount = sched.count;
    for (auto field : fields) {
        for (double bad : badValues) {
            gain_point_t row = {0, 10, 0, 1, .5};
            row.*field = bad;
            EXPECT_FALSE(gain_schedule_set_table(&sched, &row, 1));
            EXPECT_EQ(sched.count, oldCount);
            double kp, kd;
            gain_schedule_query(&sched, 7, 0, &kp, &kd);
            EXPECT_DOUBLE_EQ(kp, 1.5);
            EXPECT_DOUBLE_EQ(kd, .6);
        }
    }
    EXPECT_FALSE(gain_schedule_set_table(&sched, nullptr, 1));
    EXPECT_FALSE(gain_schedule_set_table(&sched, sched.table, SIZE_MAX));
    EXPECT_TRUE(gain_schedule_set_table(&sched, nullptr, 0));
}

TEST(GainSchedule, RejectsMalformedOrderOverlapAndSeaState) {
    gain_point_t table[] = {{0, 10, 0, 1, .5}, {10, 20, 0, 2, .5}};
    EXPECT_TRUE(gain_schedule_validate_table(table, 2));
    table[1].speed_min = 9;
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1] = {0, 5, 0, 1, .5};
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1] = {10, 10, 0, 1, .5};
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1] = {10, 20, 4, 1, .5};
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1].sea_state = -1;
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1] = {10, 20, 0, 0, .5};
    EXPECT_FALSE(gain_schedule_validate_table(table, 2));
    table[1] = {20, 30, 0, 1, 0};
    EXPECT_TRUE(gain_schedule_validate_table(table, 2));
}

TEST(GainSchedule, InterpolationContinuityAtBoundary) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    // 中点锚定：段中点处增益应等于名义值，且跨中点连续
    // v=14 是 [7,14] 与 [14,21.5] 区间交界，两侧极限都应为 seg2 名义 Kp=1.2
    double KpAt, KdAt, KpBelow, KpAbove, KdBelow, KdAbove;
    gain_schedule_query(&sched, 14.0, 0, &KpAt, &KdAt);
    gain_schedule_query(&sched, 14.0 - 1e-9, 0, &KpBelow, &KdBelow);
    gain_schedule_query(&sched, 14.0 + 1e-9, 0, &KpAbove, &KdAbove);
    EXPECT_NEAR(KpAt, 1.2, 1e-6);          // 中点处 = 名义值
    EXPECT_NEAR(KdAt, 0.5, 1e-6);
    EXPECT_NEAR(KpBelow, KpAbove, 1e-6);  // 跨交界连续
    EXPECT_NEAR(KdBelow, KdAbove, 1e-6);
}

TEST(GainSchedule, InterpolatesInsideSpeedInterval) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    // v=10.5 是中点 7 与 14 的正中，增益也应位于两锚点正中。
    gain_schedule_query(&sched, 10.5, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 1.35, 1e-9);
    EXPECT_NEAR(Kd, 0.55, 1e-9);
}

TEST(GainSchedule, HighSeaState) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    // [4,10) 海况 2 → 名义 Kp=1.0
    gain_schedule_query(&sched, 7.0, 2, &Kp, &Kd);
    EXPECT_NEAR(Kp, 1.0, 1e-9);
    EXPECT_NEAR(Kd, 0.4, 1e-9);
}

TEST(GainSchedule, SeaStateClamp) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double KpHigh, KdHigh, Kp3, Kd3;
    gain_schedule_query(&sched, 7.0, 9, &KpHigh, &KdHigh);  // 上越界 → 按 sea=3
    gain_schedule_query(&sched, 7.0, 3, &Kp3, &Kd3);
    EXPECT_NEAR(KpHigh, Kp3, 1e-9);
    EXPECT_NEAR(KdHigh, Kd3, 1e-9);

    double KpLow, KdLow, Kp0, Kd0;
    gain_schedule_query(&sched, 7.0, -1, &KpLow, &KdLow);    // 下越界 → 按 sea=0
    gain_schedule_query(&sched, 7.0, 0, &Kp0, &Kd0);
    EXPECT_NEAR(KpLow, Kp0, 1e-9);
    EXPECT_NEAR(KdLow, Kd0, 1e-9);
}

TEST(GainSchedule, SpeedAboveMax) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    // 30 kn 超过最高段 [18,25)，取末段名义值（中点 21.5 处 Kp=1.0）
    gain_schedule_query(&sched, 30.0, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 1.0, 1e-9);
    EXPECT_NEAR(Kd, 0.4, 1e-9);
}

TEST(GainSchedule, SpeedClampsFromLastMidpoint) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double KpAtMid, KdAtMid, KpAtUpperEdge, KdAtUpperEdge;
    gain_schedule_query(&sched, 21.5, 0, &KpAtMid, &KdAtMid);
    gain_schedule_query(&sched, 25.0, 0, &KpAtUpperEdge, &KdAtUpperEdge);
    EXPECT_NEAR(KpAtMid, 1.0, 1e-9);
    EXPECT_NEAR(KdAtMid, 0.4, 1e-9);
    EXPECT_NEAR(KpAtUpperEdge, KpAtMid, 1e-9);
    EXPECT_NEAR(KdAtUpperEdge, KdAtMid, 1e-9);
}

TEST(GainSchedule, SpeedBelowMin) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    // 0 kn 低于首段中点 → 取首段名义 Kp=2.0
    gain_schedule_query(&sched, 0.0, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 2.0, 1e-9);
    EXPECT_NEAR(Kd, 0.8, 1e-9);
}

TEST(GainSchedule, NegativeSpeedClampsToFirstGainPoint) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;
    gain_schedule_query(&sched, -1.0, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 2.0, 1e-9);  // 取首段
    EXPECT_NEAR(Kd, 0.8, 1e-9);
}

TEST(GainSchedule, EmptyTableUsesFallbackGains) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    gain_schedule_set_table(&sched, nullptr, 0);
    double Kp, Kd;
    gain_schedule_query(&sched, 10.0, 0, &Kp, &Kd);
    EXPECT_DOUBLE_EQ(Kp, 1.0);
    EXPECT_DOUBLE_EQ(Kd, 0.5);
}

TEST(GainSchedule, MissingSeaStateUsesFallbackGains) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    const gain_point_t t[] = {{0.0, 10.0, 1, 4.0, 2.0}};
    gain_schedule_set_table(&sched, t, 1);
    double Kp, Kd;
    gain_schedule_query(&sched, 5.0, 0, &Kp, &Kd);
    EXPECT_DOUBLE_EQ(Kp, 1.0);
    EXPECT_DOUBLE_EQ(Kd, 0.5);
}

TEST(GainSchedule, CustomTableIsInterpolated) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    const gain_point_t t[] = {
        {0.0, 10.0, 0, 4.0, 2.0},   // midpoint 5
        {10.0, 20.0, 0, 2.0, 1.0},  // midpoint 15
    };
    gain_schedule_set_table(&sched, t, 2);
    double Kp, Kd;
    gain_schedule_query(&sched, 10.0, 0, &Kp, &Kd);
    EXPECT_NEAR(Kp, 3.0, 1e-9);
    EXPECT_NEAR(Kd, 1.5, 1e-9);
}

TEST(GainSchedule, CustomTableSupportsMoreThanEightSegments) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    gain_point_t table[9];
    for (int i = 0; i < 9; ++i) {
        table[i] = gain_point_t{2.0 * i, 2.0 * i + 2.0, 0,
                                10.0 - i, 5.0 - 0.5 * i};
    }
    gain_schedule_set_table(&sched, table, 9);

    double Kp, Kd;
    gain_schedule_query(&sched, 17.0, 0, &Kp, &Kd);  // 第九段中点
    EXPECT_NEAR(Kp, 2.0, 1e-9);
    EXPECT_NEAR(Kd, 1.0, 1e-9);
}

TEST(GainSchedule, NonFiniteSpeedsReturnFiniteGains) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    double Kp, Kd;

    gain_schedule_query(&sched, -std::numeric_limits<double>::infinity(), 0, &Kp, &Kd);
    EXPECT_DOUBLE_EQ(Kp, 2.0);
    EXPECT_DOUBLE_EQ(Kd, 0.8);

    gain_schedule_query(&sched, std::numeric_limits<double>::infinity(), 0, &Kp, &Kd);
    EXPECT_DOUBLE_EQ(Kp, 1.0);
    EXPECT_DOUBLE_EQ(Kd, 0.4);

    gain_schedule_query(&sched, std::numeric_limits<double>::quiet_NaN(), 0, &Kp, &Kd);
    EXPECT_TRUE(std::isfinite(Kp));
    EXPECT_TRUE(std::isfinite(Kd));
}

TEST(GainSchedule, TinySpanTableStillInterpolates) {
    // validate 不设最小间距，span=1e-10 的合法微跨度表也必须按中点锚定插值，
    // 不得被除零防御吞成阶跃（回归：阈值曾误用 1e-9，使 v=1e-10 处 f=0 → Kp=2.0）
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    const gain_point_t t[] = {
        {0.0,   1e-10, 0, 2.0, 0.8},
        {1e-10, 2e-10, 0, 1.0, 0.4},
    };
    ASSERT_TRUE(gain_schedule_set_table(&sched, t, 2));
    double Kp, Kd;
    gain_schedule_query(&sched, 1e-10, 0, &Kp, &Kd);  // 两中点正中 → f=0.5
    EXPECT_NEAR(Kp, 1.5, 1e-12);
    EXPECT_NEAR(Kd, 0.6, 1e-12);
    gain_schedule_query(&sched, 1.6e-10, 0, &Kp, &Kd);  // 过第二中点 → 末段名义值
    EXPECT_DOUBLE_EQ(Kp, 1.0);
    EXPECT_DOUBLE_EQ(Kd, 0.4);
}

TEST(GainSchedule, TableAccessorsExposeLiveTable) {
    gain_schedule_t sched;
    gain_schedule_init(&sched);
    EXPECT_EQ(gain_schedule_table(&sched), sched.table);
    EXPECT_EQ(gain_schedule_table_count(&sched), sched.count);
    EXPECT_EQ(gain_schedule_table_count(&sched), 14u);

    const gain_point_t t[] = {{0.0, 10.0, 0, 4.0, 2.0}};
    ASSERT_TRUE(gain_schedule_set_table(&sched, t, 1));
    EXPECT_EQ(gain_schedule_table_count(&sched), 1u);
    EXPECT_DOUBLE_EQ(gain_schedule_table(&sched)[0].kp, 4.0);
}
