// test_maneuver_sequencer.cpp — 机动序列框架（对应开发文档 §4 + P7/P10/P12 整改回归）
#include "maneuver_sequencer.h"
#include <gtest/gtest.h>
#include <cmath>
#include <set>
#include <vector>

static maneuver_sequencer_cmd_t step(maneuver_sequencer_t* s, double* hdg, double rate, double dt) {
    // 简单积分航向
    *hdg += rate * dt;
    while (*hdg > 180.0) *hdg -= 360.0;
    while (*hdg <= -180.0) *hdg += 360.0;
    return maneuver_sequencer_update(s, *hdg, rate, dt);
}

TEST(ManeuverSequencer, EmptyIsDone) {
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    EXPECT_TRUE(maneuver_sequencer_done(&s));
}

TEST(ManeuverSequencer, WilliamsonStructure) {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 25.0);
    ASSERT_EQ(n, 3u);
    EXPECT_EQ(legs[0].mode, MANEUVER_LEG_MODE_RUDDER);
    EXPECT_GT(legs[0].target, 0.0);  // +δ_max
    EXPECT_EQ(legs[0].trigger, MANEUVER_LEG_TRIGGER_HEADING_REACHED);
    EXPECT_NEAR(legs[0].threshold, 60.0, 1e-9);
    EXPECT_LT(legs[1].target, 0.0);  // -δ_max
    EXPECT_NEAR(legs[1].threshold, -180.0, 1e-9);  // P12：反舵段阈值为负，与舵向一致
    EXPECT_EQ(legs[2].mode, MANEUVER_LEG_MODE_HEADING);
}

TEST(ManeuverSequencer, UTurnUsesRudderTurn) {
    // P7 整改：U-Turn 转向段应为 RUDDER 恒舵角
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, true, 25.0);
    ASSERT_EQ(n, 2u);
    EXPECT_EQ(legs[0].mode, MANEUVER_LEG_MODE_RUDDER);
    EXPECT_GT(legs[0].target, 0.0);  // 右转 +dMax
    EXPECT_EQ(legs[0].trigger, MANEUVER_LEG_TRIGGER_HEADING_REACHED);
    EXPECT_NEAR(legs[0].threshold, 180.0, 1e-9);
    EXPECT_EQ(legs[1].mode, MANEUVER_LEG_MODE_HEADING);
    EXPECT_NEAR(legs[1].target, 180.0, 1e-9);

    maneuver_leg_t legsL[MANEUVER_SEQUENCER_MAX_LEGS];
    maneuver_sequencer_u_turn(legsL, MANEUVER_SEQUENCER_MAX_LEGS, 10.0, false, 25.0);  // 用非边界航向避免 ±180 归一化歧义
    EXPECT_LT(legsL[0].target, 0.0);  // 左转 -dMax
    EXPECT_NEAR(legsL[0].threshold, -180.0, 1e-9);  // P12：左转阈值为负
    EXPECT_NEAR(legsL[1].target, ar_normalize_angle_deg(10.0 - 180.0), 1e-9);  // -170°
}

TEST(ManeuverSequencer, ZigzagStructure) {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 15.0, 3, false);
    ASSERT_EQ(n, 6u);
    for (size_t i = 0; i < n; ++i) {
        EXPECT_EQ(legs[i].mode, MANEUVER_LEG_MODE_RUDDER);
        EXPECT_EQ(legs[i].trigger, MANEUVER_LEG_TRIGGER_HEADING_REACHED);
        // P12：阈值带符号且与本段舵向一致，符号交替
        const double expect = (i % 2 == 0) ? 15.0 : -15.0;
        EXPECT_NEAR(legs[i].threshold, expect, 1e-9) << "leg " << i;
        EXPECT_GT(legs[i].target * legs[i].threshold, 0.0) << "leg " << i << " 阈值符号须与舵向一致";
    }
    EXPECT_GT(legs[0].target, 0.0);
    EXPECT_LT(legs[1].target, 0.0);
}

TEST(ManeuverSequencer, ZigzagReturnToStart) {
    // P7 整改：returnToStart 加一个 HEADING 保持段
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 15.0, 2, true);
    ASSERT_EQ(n, 5u);  // 2*2 + 1
    EXPECT_EQ(legs[n - 1].mode, MANEUVER_LEG_MODE_HEADING);
    EXPECT_EQ(legs[n - 1].next, -1);
}

TEST(ManeuverSequencer, ZigzagReturnTargetsPsi0) {
    // P12 整改：returnToStart 保持段目标 = 传入的 psi0（旧实现硬编码 0°）
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 40.0, 10.0, 15.0, 2, true);
    ASSERT_EQ(n, 5u);
    EXPECT_EQ(legs[n - 1].mode, MANEUVER_LEG_MODE_HEADING);
    EXPECT_NEAR(legs[n - 1].target, 40.0, 1e-9);
}

TEST(ManeuverSequencer, CloverleafTurnsUseRudder) {
    // P7 整改：cloverleaf 转向段应为 RUDDER
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 30.0, 20.0);
    ASSERT_EQ(n, 8u);
    for (int i = 0; i < 4; ++i) {
        EXPECT_EQ(legs[2*i].mode, MANEUVER_LEG_MODE_RUDDER) << "turn leg " << 2*i;
        EXPECT_NEAR(legs[2*i].threshold, 270.0, 1e-9);
        EXPECT_EQ(legs[2*i+1].mode, MANEUVER_LEG_MODE_HEADING) << "straight leg " << 2*i+1;
        EXPECT_EQ(legs[2*i+1].trigger, MANEUVER_LEG_TRIGGER_TIME);
    }
}

TEST(ManeuverSequencer, CloverleafLegsAreGeometricallyConsistent) {
    // 几何整改回归：四个转向段同向，直航段目标 = 前一段出转航向，
    // 总转向 4×270° = 1080°，净航向回 ψ0（四叶闭合）
    for (double psi0 : {0.0, 40.0, -120.0}) {
        maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
        const size_t n = maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, psi0, 30.0, 20.0);
        ASSERT_EQ(n, 8u);
        double hdg = psi0;      // 理想船期望航向（无超调）
        double totalTurn = 0.0;
        for (int i = 0; i < 8; ++i) {
            const maneuver_leg_t* l = &legs[i];
            EXPECT_EQ(l->next, (i < 7) ? (i + 1) : -1) << "leg " << i;
            if (l->mode == MANEUVER_LEG_MODE_RUDDER) {
                EXPECT_GT(l->target, 0.0) << "turn leg " << i << " 四段转向必须同向(+)";
                const double dpsi = l->threshold;  // P12：阈值带符号，直接即航向增量
                hdg = ar_normalize_angle_deg(hdg + dpsi);
                totalTurn += dpsi;
            } else {
                // 直航段目标航向必须等于上一段出转后的实际航向
                EXPECT_NEAR(ar_angle_diff_deg(l->target, hdg), 0.0, 1e-9)
                    << "straight leg " << i << " psi0=" << psi0;
            }
        }
        EXPECT_NEAR(totalTurn, 1080.0, 1e-9) << "psi0=" << psi0;
        EXPECT_NEAR(ar_angle_diff_deg(hdg, psi0), 0.0, 1e-9) << "psi0=" << psi0;
        // 四个直航目标互不相同（四叶指向四个不同方向）
        std::set<int> targets;
        for (int i = 1; i < 8; i += 2)
            targets.insert(static_cast<int>(std::lround(legs[i].target)));
        EXPECT_EQ(targets.size(), 4u) << "psi0=" << psi0;
    }
    // dMax 取负：整体镜像为左转四叶，几何同样自洽
    maneuver_leg_t legsL[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t nL = maneuver_sequencer_cloverleaf(legsL, MANEUVER_SEQUENCER_MAX_LEGS, 10.0, 30.0, -20.0);
    double hdg = 10.0, totalTurn = 0.0;
    for (size_t i = 0; i < nL; ++i) {
        const maneuver_leg_t* l = &legsL[i];
        if (l->mode == MANEUVER_LEG_MODE_RUDDER) {
            EXPECT_LT(l->target, 0.0);
            EXPECT_LT(l->threshold, 0.0);  // P12：左转段阈值为负，与舵向一致
            const double dpsi = l->threshold;
            hdg = ar_normalize_angle_deg(hdg + dpsi);
            totalTurn += dpsi;
        } else {
            EXPECT_NEAR(ar_angle_diff_deg(l->target, hdg), 0.0, 1e-9);
        }
    }
    EXPECT_NEAR(totalTurn, -1080.0, 1e-9);
    EXPECT_NEAR(ar_angle_diff_deg(hdg, 10.0), 0.0, 1e-9);
}

TEST(ManeuverSequencer, CloverleafGeometryClosesWithIdealShip) {
    // 几何整改回归：用理想化航向模型走完整序列——
    //   RUDDER 段：按舵角符号以恒速率转向；HEADING 段：一阶趋近目标航向。
    // 验证按段顺序推进、切段时航向与计划出段航向连续、
    // 累计航向变化 ≈ +1080°（四叶）、末段结束后航向回 ψ0。
    const double psi0 = 30.0;
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, psi0, 5.0, 20.0);
    ASSERT_EQ(n, 8u);
    // 计划进段航向：转向段出口 += sign(δ)·270°，直航段不变
    std::vector<double> planEntry = {psi0};
    for (size_t i = 0; i + 1 < n; ++i) {
        double exitH = planEntry.back();
        if (legs[i].mode == MANEUVER_LEG_MODE_RUDDER)
            exitH += legs[i].threshold;  // P12：阈值带符号，直接即计划航向增量
        planEntry.push_back(ar_normalize_angle_deg(exitH));
    }

    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_sequencer_set_legs(&s, legs, n);
    const double dt = 0.1, maxRate = 3.0;
    double hdg = psi0, lastH = psi0, cumHdg = 0.0, rate = 0.0;
    maneuver_sequencer_cmd_t cmd = {false, 0.0, 0.0};
    std::vector<int> visitOrder = {0};
    for (int k = 0; k < 20000 && !maneuver_sequencer_done(&s); ++k) {
        hdg = ar_normalize_angle_deg(hdg + rate * dt);   // 理想船积分航向
        cumHdg += ar_angle_diff_deg(hdg, lastH);
        lastH = hdg;
        const int prev = maneuver_sequencer_current_index(&s);
        cmd = maneuver_sequencer_update(&s, hdg, rate, dt);
        if (maneuver_sequencer_current_index(&s) != prev && !maneuver_sequencer_done(&s)) {  // 切段：航向须与计划进段航向连续
            const int cur = maneuver_sequencer_current_index(&s);
            visitOrder.push_back(cur);
            ASSERT_LT(cur, (int)planEntry.size());
            EXPECT_NEAR(ar_angle_diff_deg(planEntry[cur], hdg), 0.0, 1.5)
                << "enter leg " << cur;
            if (legs[cur].mode == MANEUVER_LEG_MODE_HEADING) {
                EXPECT_NEAR(ar_angle_diff_deg(legs[cur].target, hdg), 0.0, 1.5)
                    << "straight target mismatch at leg " << cur;
            }
        }
        if (cmd.is_heading) {                        // 一阶趋近目标航向
            const double diff = ar_angle_diff_deg(cmd.heading, hdg);
            rate = std::max(-maxRate, std::min(maxRate, 2.0 * diff));
        } else {                                     // 恒舵角 → 恒转向率
            rate = (cmd.rudder > 0.0) ? maxRate : -maxRate;
        }
    }
    EXPECT_TRUE(maneuver_sequencer_done(&s));
    EXPECT_EQ(visitOrder, (std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7}));
    EXPECT_NEAR(cumHdg, 1080.0, 8.0);               // 四叶总航向变化
    EXPECT_NEAR(ar_angle_diff_deg(hdg, psi0), 0.0, 1.5); // 净回 ψ0，图案闭合
}

TEST(ManeuverSequencer, SearchTurnsUseRudder) {
    // P7 整改：search 转向段应为 RUDDER
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_search(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 30.0, 10.0, 3, 20.0);
    ASSERT_EQ(n, 6u);  // 3 cycles × 2
    for (int c = 0; c < 3; ++c) {
        EXPECT_EQ(legs[2*c].mode, MANEUVER_LEG_MODE_HEADING);      // 直航
        EXPECT_EQ(legs[2*c+1].mode, MANEUVER_LEG_MODE_RUDDER);     // 右转
        EXPECT_NEAR(legs[2*c+1].threshold, 90.0, 1e-9);
        EXPECT_GT(legs[2*c+1].target, 0.0);                        // +dMax 右舵
    }
}

TEST(ManeuverSequencer, SearchTargetsFollowSignedTurnsAcrossAngleBoundary) {
    for (double start : {0.0, 40.0, -170.0, 170.0}) {
        for (double rudder : {-20.0, 20.0}) {
            maneuver_leg_t legs[8];
            ASSERT_EQ(maneuver_sequencer_search(legs, 8, start, 1, 1, 4, rudder), 8u);
            double heading = start;
            for (int i = 0; i < 4; ++i) {
                EXPECT_NEAR(ar_angle_diff_deg(legs[2*i].target, heading), 0, 1e-12);
                EXPECT_DOUBLE_EQ(legs[2*i+1].threshold, rudder > 0 ? 90.0 : -90.0);
                heading = ar_normalize_angle_deg(heading + legs[2*i+1].threshold);
            }
            EXPECT_NEAR(ar_angle_diff_deg(heading, start), 0, 1e-12);
        }
    }
}

TEST(ManeuverSequencer, SearchRejectsNoTurnOrIncompleteSequence) {
    maneuver_leg_t legs[8];
    EXPECT_EQ(maneuver_sequencer_search(legs, 8, 0, 1, 1, 4, 0), 0u);
    EXPECT_EQ(maneuver_sequencer_search(legs, 7, 0, 1, 1, 4, 20), 0u);
    EXPECT_EQ(maneuver_sequencer_search(legs, 8, 0, 1, 1, 4, NAN), 0u);
}

TEST(ManeuverSequencer, CirclesStructure) {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 15.0, 360.0);
    ASSERT_EQ(n, 1u);
    EXPECT_EQ(legs[0].mode, MANEUVER_LEG_MODE_RUDDER);
    EXPECT_NEAR(legs[0].target, 15.0, 1e-9);
    EXPECT_EQ(legs[0].trigger, MANEUVER_LEG_TRIGGER_HEADING_REACHED);
    EXPECT_NEAR(legs[0].threshold, 360.0, 1e-9);
}

TEST(ManeuverSequencer, TimeTriggerAdvances) {
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_leg_t legs[2] = {
        {MANEUVER_LEG_MODE_HEADING, 10.0, MANEUVER_LEG_TRIGGER_TIME, 1.0, 1},
        {MANEUVER_LEG_MODE_HEADING, 20.0, MANEUVER_LEG_TRIGGER_NONE, 0.0, -1},
    };
    maneuver_sequencer_set_legs(&s, legs, 2);
    double hdg = 0.0;
    double dt = 0.1;
    maneuver_sequencer_cmd_t cmd = {false, 0.0, 0.0};
    for (int k = 0; k < 15 && !maneuver_sequencer_done(&s); ++k) {
        cmd = step(&s, &hdg, 0.0, dt);
    }
    EXPECT_EQ(maneuver_sequencer_current_index(&s), 1);  // 1 s 后切到段 1
    EXPECT_NEAR(cmd.heading, 20.0, 1e-9);
}

TEST(ManeuverSequencer, HeadingReachedTriggerAdvances) {
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_leg_t legs[2] = {
        {MANEUVER_LEG_MODE_RUDDER, 20.0, MANEUVER_LEG_TRIGGER_HEADING_REACHED, 90.0, 1},
        {MANEUVER_LEG_MODE_HEADING, 0.0, MANEUVER_LEG_TRIGGER_NONE, 0.0, -1},
    };
    maneuver_sequencer_set_legs(&s, legs, 2);
    double hdg = 0.0;
    double dt = 0.1;
    maneuver_sequencer_cmd_t cmd = {false, 0.0, 0.0};
    for (int k = 0; k < 200 && !maneuver_sequencer_done(&s); ++k) {
        cmd = step(&s, &hdg, 5.0, dt);  // 5°/s 转向，18 s 转 90°
    }
    EXPECT_EQ(maneuver_sequencer_current_index(&s), 1);  // 累计 90° 后切段
}

TEST(ManeuverSequencer, HeadingReachedIsDirectionAware) {
    // P12 整改回归：反舵段的顺漂预触发。
    // 段1 右舵转 +30°；段2 反舵、阈值 -20°。进入段2 后船因惯性仍沿旧方向
    // 顺漂（cumHeading 继续正向增长，甚至远超 |-20°|），触发器不得切段；
    // 直到船真正反向、累计航向变化过 -20° 才允许切段。
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_leg_t legs[3] = {
        {MANEUVER_LEG_MODE_RUDDER, +20.0, MANEUVER_LEG_TRIGGER_HEADING_REACHED, +30.0, 1},
        {MANEUVER_LEG_MODE_RUDDER, -20.0, MANEUVER_LEG_TRIGGER_HEADING_REACHED, -20.0, 2},
        {MANEUVER_LEG_MODE_HEADING, 0.0, MANEUVER_LEG_TRIGGER_NONE, 0.0, -1},
    };
    maneuver_sequencer_set_legs(&s, legs, 3);
    double hdg = 0.0;
    const double dt = 0.1;
    // 段1：+5°/s 右转，累计 +30° 后切到段2
    for (int k = 0; k < 200 && maneuver_sequencer_current_index(&s) == 0; ++k) step(&s, &hdg, 5.0, dt);
    ASSERT_EQ(maneuver_sequencer_current_index(&s), 1);
    const double hdgAtLeg2Entry = hdg;  // ≈ +30°
    // 顺漂阶段：舵已反，航向仍 +5°/s 增长 8 s（累计 +40°。
    // 旧逻辑 |cum|>=|thr| 在顺漂 +20° 时就会误切段）
    for (int k = 0; k < 80; ++k) {
        step(&s, &hdg, 5.0, dt);
        ASSERT_EQ(maneuver_sequencer_current_index(&s), 1) << "顺漂阶段不得触发（k=" << k << "）";
    }
    // 船真正反向：-5°/s，从 +40° 回摆，净变化过 -20° 后应切段
    bool advanced = false;
    for (int k = 0; k < 300 && !advanced; ++k) {
        step(&s, &hdg, -5.0, dt);
        if (maneuver_sequencer_current_index(&s) == 2) {
            advanced = true;
            // 切段点相对段2入口的真实航向变化必须已达 -20°（容差一步 0.5°）
            EXPECT_LE(ar_angle_diff_deg(hdg, hdgAtLeg2Entry), -19.5);
        }
    }
    EXPECT_TRUE(advanced) << "真正反向过阈值后必须切段";
}

TEST(ManeuverSequencer, RateTriggerAdvances) {
    // MANEUVER_LEG_TRIGGER_RATE：恒速率场景 |rate| ≤ threshold 才切段
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_leg_t legs[2] = {
        {MANEUVER_LEG_MODE_RUDDER, 20.0, MANEUVER_LEG_TRIGGER_RATE, 0.5, 1},
        {MANEUVER_LEG_MODE_HEADING, 45.0, MANEUVER_LEG_TRIGGER_NONE, 0.0, -1},
    };
    maneuver_sequencer_set_legs(&s, legs, 2);
    double hdg = 0.0;
    const double dt = 0.1;
    // 恒速率 5°/s 高于阈值 0.5°/s：不得切段，持续输出段 0 舵令
    for (int k = 0; k < 50; ++k) {
        const maneuver_sequencer_cmd_t cmd = step(&s, &hdg, 5.0, dt);
        ASSERT_EQ(maneuver_sequencer_current_index(&s), 0) << "beat " << k << "：|rate|>阈值不得切段";
        EXPECT_FALSE(cmd.is_heading);
        EXPECT_NEAR(cmd.rudder, 20.0, 1e-9);
    }
    // 速率降至阈值边界（≤）：立即切到段 1
    step(&s, &hdg, 0.5, dt);
    EXPECT_EQ(maneuver_sequencer_current_index(&s), 1);
    const maneuver_sequencer_cmd_t cmd = step(&s, &hdg, 0.0, dt);
    EXPECT_TRUE(cmd.is_heading);
    EXPECT_NEAR(cmd.heading, 45.0, 1e-9);
}

TEST(ManeuverSequencer, LegsAccessorsExposeLoadedSequence) {
    // legs()/leg_count() 直通断言：装载后逐段内容与输入一致
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    EXPECT_EQ(maneuver_sequencer_leg_count(&s), 0u);
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 25.0);
    ASSERT_EQ(n, 3u);
    maneuver_sequencer_set_legs(&s, legs, n);
    EXPECT_EQ(maneuver_sequencer_leg_count(&s), n);
    const maneuver_leg_t* loaded = maneuver_sequencer_legs(&s);
    ASSERT_NE(loaded, nullptr);
    for (size_t i = 0; i < n; ++i) {
        EXPECT_EQ(loaded[i].mode, legs[i].mode) << "leg " << i;
        EXPECT_DOUBLE_EQ(loaded[i].target, legs[i].target) << "leg " << i;
        EXPECT_EQ(loaded[i].trigger, legs[i].trigger) << "leg " << i;
        EXPECT_DOUBLE_EQ(loaded[i].threshold, legs[i].threshold) << "leg " << i;
        EXPECT_EQ(loaded[i].next, legs[i].next) << "leg " << i;
    }
}

TEST(ManeuverSequencer, SetLegsNullClearsSequence) {
    // set_legs(NULL, n>0) 不得 memcpy 空指针，按空序列处理
    maneuver_sequencer_t s;
    maneuver_sequencer_init(&s);
    maneuver_leg_t legs[1] = {{MANEUVER_LEG_MODE_HEADING, 10.0, MANEUVER_LEG_TRIGGER_NONE, 0.0, -1}};
    maneuver_sequencer_set_legs(&s, legs, 1);
    ASSERT_FALSE(maneuver_sequencer_done(&s));
    maneuver_sequencer_set_legs(&s, nullptr, 3);
    EXPECT_TRUE(maneuver_sequencer_done(&s));
    EXPECT_EQ(maneuver_sequencer_leg_count(&s), 0u);
    double hdg = 0.0;
    const maneuver_sequencer_cmd_t cmd = step(&s, &hdg, 0.0, 0.1);
    EXPECT_FALSE(cmd.is_heading);
    EXPECT_DOUBLE_EQ(cmd.rudder, 0.0);
}

TEST(ManeuverSequencer, PresetsRejectDegenerateParameters) {
    // N-02 回归：退化参数（非有限/零舵角/非正时长/阈值符号与舵向相反）必须返回 0，
    // 否则会产生 NaN 舵令、永不切段的挂死序列或瞬间刷段序列
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    EXPECT_EQ(maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 0.0), 0u);   // 恒 0 舵 → 挂死
    EXPECT_EQ(maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, NAN), 0u);
    EXPECT_EQ(maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, NAN, 25.0), 0u);
    EXPECT_EQ(maneuver_sequencer_williamson(nullptr, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 25.0), 0u);
    EXPECT_EQ(maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, true, 0.0), 0u);
    EXPECT_EQ(maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, true, INFINITY), 0u);
    EXPECT_EQ(maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, NAN, false, 25.0), 0u);
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 0.0, 5, false), 0u);   // 阈值 0 → 瞬间刷段
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 0.0, 10.0, 5, false), 0u);   // 恒 0 舵 → 挂死
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, -10.0, 5, false), 0u); // 阈值符号与舵向相反 → 挂死
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, NAN, 10.0, 5, false), 0u);
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 10.0, 0, false), 0u);
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 10.0, -1, false), 0u);
    EXPECT_EQ(maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 360.0), 0u);
    EXPECT_EQ(maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 15.0, 0.0), 0u);    // 阈值 0 → 瞬间结束
    EXPECT_EQ(maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 15.0, -360.0), 0u); // 阈值符号与舵向相反 → 挂死
    EXPECT_EQ(maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, NAN, 360.0), 0u);
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 30.0, NAN), 0u);  // NaN 舵令
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 30.0, 0.0), 0u);
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 0.0, 20.0), 0u);  // t_leg=0 → 瞬间刷段
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, -30.0, 20.0), 0u);
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, NAN, 30.0, 20.0), 0u);
    // 合法参数不受影响（同号负值为合法镜像机动）
    EXPECT_EQ(maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 25.0), 3u);
    EXPECT_EQ(maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, 10.0, false, 25.0), 2u);
    EXPECT_EQ(maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, -10.0, -15.0, 5, true), 11u);
    EXPECT_EQ(maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, -15.0, 360.0), 1u);
    EXPECT_EQ(maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 30.0, -20.0), 8u);
}
