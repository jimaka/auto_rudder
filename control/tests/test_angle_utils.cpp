// test_angle_utils.cpp — 角度归一化与差值（对应开发文档 §3.6 前置用例）
#include "angle_utils.h"
#include <gtest/gtest.h>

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
