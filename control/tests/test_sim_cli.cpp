/* ar_sim CLI 回归测试：参数解析拒绝与退出码语义（0=PASS 1=FAIL 2=INVALID 3=IO）。
 * 进程内驱动 sim/main.c（main 重命名为 ar_sim_main），直接断言返回码；
 * 全部用例只跑极短仿真（≤数百拍）或在参数解析/门槛阶段返回，毫秒级完成。 */
#include <gtest/gtest.h>

#include <initializer_list>
#include <vector>

#define main ar_sim_main
#include "../sim/main.c"
#undef main

namespace {

int RunSimCli(std::initializer_list<const char*> args) {
    std::vector<char*> argv;
    argv.reserve(args.size());
    for (const char* a : args) argv.push_back(const_cast<char*>(a));
    return ar_sim_main(static_cast<int>(argv.size()), argv.data());
}

}  // namespace

/* 用法/参数错误须为 INVALID(2)，与性能 FAIL(1) 区分（曾一律 exit 1） */
TEST(SimCliExitCode, UsageErrorsReturn2) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--nonsense"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--K"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--scenario"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--sea"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--out"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--scenario", "nonexistent"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--maneuver", "bogus"}), 2);
}

/* take_val 不得吞掉下一个 flag（--out --all 曾把 "--all" 当路径并静默丢失 --all） */
TEST(SimCliExitCode, FlagLikeValuesRejected) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--out", "--all"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--scenario", "--all"}), 2);
}

/* 过短时长跨模式口径统一：ident/trial/maneuver 与 esc/tune 一样判 INVALID(2) */
TEST(SimCliExitCode, TooShortDurationIsInvalidInAllModes) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--ident", "--seconds", "0.02"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--trial", "--seconds", "0.02"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--maneuver", "zigzag", "--seconds", "0.02"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--esc", "--seconds", "0.02"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--tune", "--seconds", "0.02"}), 2);
}

/* 极点配置增益门槛只约束读 K/T 覆盖值的模式（--list --T 1 曾被误拒） */
TEST(SimCliExitCode, PoleGateAppliesOnlyWhereKTOverrideUsed) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--list", "--T", "1"}), 0);
    EXPECT_EQ(RunSimCli({"ar_sim", "--scenario", "step_typical", "--T", "1"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--ident", "--T", "1", "--seconds", "120"}), 2);
}

/* --validate 跑内置矩阵，覆盖 flag 曾静默忽略 → 显式拒绝 */
TEST(SimCliExitCode, ValidateRejectsOverrides) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--validate", "--speed", "50"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--validate", "--K", "0.3"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--validate", "--sea", "2"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--validate", "--dist"}), 2);
}

/* --leg/--seconds 须为仿真拍长 0.02s 整数倍（非整拍值曾被静默截断且显示失真） */
TEST(SimCliExitCode, DurationMustBeWholeSteps) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--list", "--leg", "0.05"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--list", "--seconds", "120.005"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--list", "--leg", "0.06"}), 0);
    EXPECT_EQ(RunSimCli({"ar_sim", "--list", "--seconds", "0.02"}), 0);
}

/* --plant nomoto|mmg 解析（MMG：KVLCC2 MMG 内核，门禁档判据——有限即 PASS） */
TEST(SimCliExitCode, PlantFlagParses) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "nomoto", "--scenario", "step_typical"}), 0);
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "mmg", "--scenario", "step_typical"}), 0);
}

/* --plant 非法值/缺值拒绝（与既有 CLI 错误口径一致，退出码 2） */
TEST(SimCliExitCode, PlantFlagRejectsUnknown) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "bogus"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant"}), 2);
}

/* MMG 模式范围门：--trial/--esc/--tune 属阶段二，拒绝并返回 2（方案 §6.2） */
TEST(SimCliExitCode, MmgRejectsTunerModes) {
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "mmg", "--trial"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "mmg", "--esc"}), 2);
    EXPECT_EQ(RunSimCli({"ar_sim", "--plant", "mmg", "--tune"}), 2);
}
