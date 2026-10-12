// test_angle_utils.cpp — 角度归一化与差值（对应开发文档 §3.6 前置用例）
#include "angle_utils.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

TEST(AngleUtils, NormalizePositiveBoundary) {
    // 左开右闭：(−180, 180]，+180 必须保留为 +180
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(180.0), 180.0);
}

TEST(AngleUtils, NormalizeNegativeBoundary) {
    // -180 应折叠为 +180（左开）
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(-180.0), 180.0);
}

TEST(AngleUtils, NormalizePositiveFold) {
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(540.0), 180.0);   // 540 - 360 = 180
}

TEST(AngleUtils, NormalizeNegativeFold) {
    EXPECT_NEAR(ar_normalize_angle_deg(-541.0), 179.0, 1e-12);
}

TEST(AngleUtils, DiffAcrossZeroPositive) {
    EXPECT_NEAR(ar_angle_diff_deg(1.0, 359.0), 2.0, 1e-12);
}

TEST(AngleUtils, DiffAcrossZeroNegative) {
    EXPECT_NEAR(ar_angle_diff_deg(359.0, 1.0), -2.0, 1e-12);
}

TEST(AngleUtils, RadDegConsistency) {
    EXPECT_NEAR(ar_normalize_angle_rad(ar_normalize_angle_deg(170.0) * AR_DEG2RAD),
                170.0 * AR_DEG2RAD, 1e-12);
}

TEST(AngleUtils, RadBoundariesAndFullTurns) {
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(AR_PI), AR_PI);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(-AR_PI), AR_PI);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(3.0 * AR_PI), AR_PI);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(-3.0 * AR_PI), AR_PI);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(2.0 * AR_PI), 0.0);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(-2.0 * AR_PI), 0.0);
}

TEST(AngleUtils, InRangeValuesAreUnchanged) {
    for (const double a : {0.0, -0.0, 0.1, -0.1, 179.9, -179.9}) {
        EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(a), a);
        EXPECT_EQ(std::signbit(ar_normalize_angle_deg(a)), std::signbit(a));
    }
    for (const double a : {0.0, -0.0, 0.1, -0.1, 3.0, -3.0}) {
        EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(a), a);
        EXPECT_EQ(std::signbit(ar_normalize_angle_rad(a)), std::signbit(a));
    }
    // 旧实现折叠完整负圈时产生 +0，保持这一行为。
    EXPECT_FALSE(std::signbit(ar_normalize_angle_deg(-360.0)));
    EXPECT_FALSE(std::signbit(ar_normalize_angle_rad(-2.0 * AR_PI)));
}

TEST(AngleUtils, NonFiniteInputsReturnNaN) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double a : {inf, -inf, nan}) {
        EXPECT_TRUE(std::isnan(ar_normalize_angle_deg(a)));
        EXPECT_TRUE(std::isnan(ar_normalize_angle_rad(a)));
        EXPECT_TRUE(std::isnan(ar_angle_diff_deg(a, 10.0)));
        EXPECT_TRUE(std::isnan(ar_angle_diff_deg(10.0, a)));
        EXPECT_TRUE(std::isnan(ar_angle_diff_rad(a, 1.0)));
        EXPECT_TRUE(std::isnan(ar_angle_diff_rad(1.0, a)));
    }
}

TEST(AngleUtils, HugeFiniteAnglesAndOppositeDifferences) {
    const double largest = std::numeric_limits<double>::max();
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(1e20), -80.0);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(-1e20), 80.0);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(largest), 128.0);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_deg(-largest), -128.0);
    // 两个有限操作数直接相减会溢出；期望仍是有限的最短角差。
    EXPECT_DOUBLE_EQ(ar_angle_diff_deg(largest, -largest), -104.0);
    EXPECT_DOUBLE_EQ(ar_angle_diff_deg(-largest, largest), 104.0);
    EXPECT_DOUBLE_EQ(ar_angle_diff_deg(largest, largest), 0.0);

    const double expected = std::remainder(largest, 2.0 * AR_PI);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(largest), expected);
    EXPECT_DOUBLE_EQ(ar_normalize_angle_rad(-largest), -expected);
    EXPECT_DOUBLE_EQ(ar_angle_diff_rad(largest, -largest), 2.0 * expected);
    EXPECT_DOUBLE_EQ(ar_angle_diff_rad(-largest, largest), -2.0 * expected);
    EXPECT_DOUBLE_EQ(ar_angle_diff_rad(largest, largest), 0.0);
}
