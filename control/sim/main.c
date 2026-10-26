/* main.c — 闭环仿真执行器（对应开发文档 §10.2）
 *   用法：ar_sim --scenario step --K 0.2 --T 8 --seconds 120 --out step.csv
 *
 * 移植约定：
 *   std::string 参数值 → const char*（直接指向 argv，进程生命周期内有效）；
 *   std::vector<Scenario> → 定长数组 + 个数；std::vector<Leg> → maneuver_leg_t 定长数组
 *   （容量 MANEUVER_SEQUENCER_MAX_LEGS，预置序列最大 8 段，不截断）；
 *   含堆数组的结果（sim_result_t/tune_result_t）与 simulator_t 的 last_samples
 *   在 return 前显式 *_free（ASAN 构建不泄漏）；printf 格式串逐字节保持原样。
 */
#include "simulator.h"
#include "scenarios.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <math.h>

static void print_help(void) {
    printf("Usage: ar_sim [options]\n");
    printf("  --list              列出内置场景\n");
    printf("  --all               跑全部默认矩阵\n");
    printf("  --scenario <name>   指定场景名\n");
    printf("  --ident             跑 RLS 闭环辨识场景\n");
    printf("  --trial             跑自动 Z 形辨识试验（试验后自动出辨识 K/T 并应用极点配置增益）\n");
    printf("  --esc               跑 ESC 长期场景\n");
    printf("  --tune              跑自动调参收敛试验（RLS→极点配置→ESC 全链路，导出 K̂/T̂/J/增益轨迹）\n");
    printf("  --maneuver <name>   跑六机动形态场景 (williamson/uturn/zigzag/circles/cloverleaf/search)\n");
    printf("  --validate          跑全验证矩阵 + 实时性测量（内置船参/海况矩阵，--K/--T/--speed/--sea/--dist 不适用）\n");
    printf("  --K <val>           覆盖船参数 K\n");
    printf("  --T <val>           覆盖船参数 T\n");
    printf("  --speed <val>       覆盖船速 (kn)\n");
    printf("  --leg <val>         覆盖 Z 形参考翻转周期 (s，须为 0.02 整数倍，仅 --tune/--esc 激励相关；默认按 4T 与 4/(ζωn) 自适应)\n");
    printf("  --sea <val>         覆盖海况 (0-3)，缩放风/浪/噪声扰动强度（1=基准）\n");
    printf("  --dist              启用风/浪/噪声干扰\n");
    printf("  --plant <name>      选择被控对象 nomoto|mmg（默认 nomoto；mmg 为 KVLCC2 MMG 三自由度内核，\n");
    printf("                      --trial/--esc/--tune 在 mmg 模式属阶段二范围，入口拒绝）\n");
    printf("  --seconds <val>     覆盖总时长 (0.02..86400 s，须为 0.02 整数倍)\n");
    printf("  --out <path>        导出 CSV 路径\n");
    printf("退出码: 0=PASS  1=FAIL(性能不达标)  2=INVALID(用法/参数错误或试验未有效执行)  3=IO 错误\n");
}

/* 取下一参数值；缺失时报错（原 takeVal lambda，显式传 i 指针模拟引用捕获）。
 * 拒绝以 '-' 开头的值：否则会吞掉下一个选项（--out --all 曾把 "--all" 当路径，
 * --all 静默丢失）。消息带 INVALID 前缀，与参数错误出口语义一致。 */
static bool take_val(int argc, char** argv, int* i, const char* flag, const char** val) {
    if (*i + 1 >= argc) {
        fprintf(stderr, "INVALID: %s 缺少参数值\n", flag);
        return false;
    }
    if (argv[*i + 1][0] == '-') {
        fprintf(stderr, "INVALID: %s 的参数 '%s' 以 '-' 开头，疑似另一个选项\n", flag, argv[*i + 1]);
        return false;
    }
    *val = argv[++(*i)];
    return true;
}

/* 安全数值解析：非法输入返回 false 而不是让 std::stod/stoi 抛异常终止进程
 * （std::stod/stoi 底层即 strtod/strtol + ERANGE 检查，语义逐条对齐） */
static bool parse_double(const char* s, double* out) {
    char* end = NULL;
    double v;
    errno = 0;
    v = strtod(s, &end);
    if (end == s || *end != '\0' || errno == ERANGE || !isfinite(v)) return false;
    *out = v;
    return true;
}
static bool parse_int(const char* s, int* out) {
    char* end = NULL;
    long v;
    errno = 0;
    v = strtol(s, &end, 10);
    if (end == s || *end != '\0' || errno == ERANGE || v < INT_MIN || v > INT_MAX) return false;
    *out = (int)v;
    return true;
}

/* 极点配置增益门槛（ζ=0.85、ωn=0.25 缺省下 Kp 有限且为正、Kd 有限且非负）。
 * 只在实际读取 K/T 覆盖值的模式入口调用；--list/--validate 不读覆盖值，不受此门槛约束。 */
static bool pole_placement_ok(double K, double T) {
    const double kp = 0.25 * 0.25 * T / K;
    const double kd = (2.0 * 0.85 * 0.25 * T - 1.0) / K;
    return isfinite(kp) && kp > 0.0 && isfinite(kd) && kd >= 0.0;
}

/* 各机动的默认仿真时长（s）：序列必须能在该时长内真实执行完毕。
 * cloverleaf 为 4×(270° 回转 + 20 s 直航)，典型船 (K=0.2) 约需 380 s；
 * search 为边长递增方搜，典型船约需 250 s；其余 300 s 足够。 */
static double default_maneuver_sec(const char* m) {
    if (strcmp(m, "cloverleaf") == 0) return 480.0;
    if (strcmp(m, "search") == 0)     return 360.0;
    return 300.0;
}

/* 对应原内联 std::string 拼接：p.substr(0,dot) + "_" + name + p.substr(dot)
 * （无 '.' 时 p + "_" + name；dot 取路径中最后一个 '.'，与 find_last_of 一致）。
 * 返回堆分配字符串，调用方负责 free。 */
static char* suffix_path(const char* path, const char* name) {
    const char* dot = strrchr(path, '.');
    const size_t base = dot ? (size_t)(dot - path) : strlen(path);
    const size_t need = base + 1 + strlen(name) + (dot ? strlen(dot) : 0) + 1;
    char* p = (char*)malloc(need);
    if (!p) { fprintf(stderr, "错误: 内存分配失败\n"); exit(1); }
    memcpy(p, path, base);
    p[base] = '_';
    strcpy(p + base + 1, name);
    if (dot) strcat(p, dot);
    return p;
}

int main(int argc, char** argv) {
    const char* scenarioName = "step_typical";
    const char* outPath = NULL;
    const char* maneuverName = NULL;
    bool runAll = false;
    bool listOnly = false;
    bool runIdent = false;
    bool runTrial = false;
    bool runEscMode = false;
    bool runTuneMode = false;
    bool runValidateMode = false;
    bool runManeuverMode = false;
    double Koverride = -1.0, Toverride = -1.0, secOverride = -1.0;
    double speedOverride = -1.0, legOverride = -1.0;
    int    seaOverride = -1;
    bool   distOverride = false;
    bool   hasDistOverride = false;
    bool   plantMmg = false;   /* --plant mmg：MMG 三自由度内核（默认 nomoto） */
    bool ioOk = true;

    /* 统一的位置无关参数解析：所有模式标志与选项顺序任意；
     * 未知参数或缺/错参数值 → 报错 + 用法 + 退出码 2（与性能 FAIL=1 区分） */
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const char* v = NULL;
        if (strcmp(a, "--list") == 0) listOnly = true;
        else if (strcmp(a, "--all") == 0) runAll = true;
        else if (strcmp(a, "--ident") == 0) runIdent = true;
        else if (strcmp(a, "--trial") == 0) runTrial = true;
        else if (strcmp(a, "--esc") == 0) runEscMode = true;
        else if (strcmp(a, "--tune") == 0) runTuneMode = true;
        else if (strcmp(a, "--validate") == 0) runValidateMode = true;
        else if (strcmp(a, "--dist") == 0) { distOverride = true; hasDistOverride = true; }
        else if (strcmp(a, "--plant") == 0) {
            if (!take_val(argc, argv, &i, "--plant", &v)) { print_help(); return 2; }
            if (strcmp(v, "nomoto") == 0) plantMmg = false;
            else if (strcmp(v, "mmg") == 0) plantMmg = true;
            else { fprintf(stderr, "INVALID: --plant 仅支持 nomoto|mmg\n"); return 2; }
        }
        else if (strcmp(a, "--maneuver") == 0) {
            if (!take_val(argc, argv, &i, "--maneuver", &v)) { print_help(); return 2; }
            runManeuverMode = true; maneuverName = v;
        }
        else if (strcmp(a, "--scenario") == 0) {
            if (!take_val(argc, argv, &i, "--scenario", &v)) { print_help(); return 2; }
            scenarioName = v;
        }
        else if (strcmp(a, "--K") == 0 || strcmp(a, "--T") == 0 || strcmp(a, "--seconds") == 0
                 || strcmp(a, "--speed") == 0 || strcmp(a, "--leg") == 0) {
            if (!take_val(argc, argv, &i, a, &v)) { print_help(); return 2; }
            double d = 0.0;
            if (!parse_double(v, &d)) {
                fprintf(stderr, "INVALID: %s 的参数 '%s' 不是有效数值\n", a, v);
                return 2;
            }
            if ((strcmp(a, "--speed") == 0 && (d < 0.0 || d > 100.0))
                || (strcmp(a, "--speed") != 0 && d <= 0.0)
                || ((strcmp(a, "--seconds") == 0 || strcmp(a, "--leg") == 0)
                    && (d < 0.02 || d > 86400.0))) {
                fprintf(stderr, "INVALID: %s 参数超出支持范围\n", a);
                return 2;
            }
            /* 运行循环以 (int)(sec/0.02) 截断计拍：非整拍时长会被静默改短且显示失真，
             * 入口直接拒绝（仿真拍长固定 0.02 s，容差吸收二进制浮点尾差） */
            if (strcmp(a, "--seconds") == 0 || strcmp(a, "--leg") == 0) {
                const double steps = d / 0.02;
                if (fabs(steps - floor(steps + 0.5)) > 1e-6) {
                    fprintf(stderr, "INVALID: %s 必须是仿真步长 0.02s 的整数倍\n", a);
                    return 2;
                }
            }
            if (strcmp(a, "--K") == 0) Koverride = d;
            else if (strcmp(a, "--T") == 0) Toverride = d;
            else if (strcmp(a, "--seconds") == 0) secOverride = d;
            else if (strcmp(a, "--speed") == 0) speedOverride = d;
            else legOverride = d;
        }
        else if (strcmp(a, "--sea") == 0) {
            if (!take_val(argc, argv, &i, "--sea", &v)) { print_help(); return 2; }
            if (!parse_int(v, &seaOverride) || seaOverride < 0 || seaOverride > 3) {
                fprintf(stderr, "INVALID: --sea 的参数 '%s' 必须是 0..3 整数\n", v);
                return 2;
            }
        }
        else if (strcmp(a, "--out") == 0) {
            if (!take_val(argc, argv, &i, "--out", &v)) { print_help(); return 2; }
            outPath = v;
        }
        else if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) { print_help(); return 0; }
        else {
            fprintf(stderr, "INVALID: 未知参数 '%s'\n", a);
            print_help();
            return 2;
        }
    }

    /* MMG 模式范围门：--trial/--esc/--tune 依赖"辨识→极点配置"闭环，
     * KVLCC2 等效 T<0 使该链断裂（方案 §4.4/§6.2），阶段一明确拒绝 */
    if (plantMmg && (runTrial || runEscMode || runTuneMode)) {
        fprintf(stderr, "INVALID: --trial/--esc/--tune 在 MMG 模式属阶段二范围，暂不支持\n");
        return 2;
    }

    scenario_t matrix[3];  /* 默认矩阵固定 3 项 */
    const size_t matrixCount = scenarios_default_matrix(matrix, sizeof(matrix) / sizeof(matrix[0]));

    if (listOnly) {
        for (size_t i = 0; i < matrixCount; ++i) printf("%s\n", matrix[i].name);
        return 0;
    }

    if (runIdent) {
        /* RLS 闭环辨识场景 */
        simulator_t sim;
        simulator_init(&sim);
        sim.plantKind = plantMmg ? PLANT_MMG : PLANT_NOMOTO;
        sim.dt = 0.02;
        double K = (Koverride > 0) ? Koverride : 0.2;
        double T = (Toverride > 0) ? Toverride : 8.0;
        /* MMG 模式跳过极点配置门槛（等效 T<0 会被误拒，增益改走等效桥接 |K|,|T|） */
        if (!plantMmg && !pole_placement_ok(K, T)) {
            fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
            simulator_free(&sim);
            return 2;
        }
        double sec = (secOverride > 0) ? secOverride : 120.0;
        ident_result_t r = simulator_run_ident(&sim, K, T, speedOverride >= 0 ? speedOverride : 10.0, sec);
        printf("RLS 辨识结果: K=%.4f (真值 %.2f), T=%.4f (真值 %.2f), valid=%d excited=%d\n",
               r.Khat, K, r.That, T, r.valid, r.excited);
        /* MMG 模式为报告制（方案 §6.2）：辨识器物理门限拒负 T，容差判据 N/A，
         * PASS = 试验有效执行（有激励且数值有限） */
        bool ok = plantMmg ? r.excited
                           : r.valid && fabs(r.Khat - K) < 0.05 && fabs(r.That - T) < 2.0;
        /* 全程无有效激励样本（时长不足以构成一次有效试验）判 INVALID，
         * 与 esc/tune 的"无完整窗口"口径对齐，不再混入性能 FAIL */
        const bool invalid = !r.excited;
        printf("%s\n", invalid ? "INVALID" : ok ? "PASS" : "FAIL");
        if (outPath && *outPath) { ioOk = simulator_export_last_csv(&sim, outPath); if (ioOk) printf("CSV 导出: %s\n", outPath); }
        simulator_free(&sim);
        return !ioOk ? 3 : invalid ? 2 : ok ? 0 : 1;
    }

    /* --trial 跑自动 Z 形辨识试验（P14） */
    if (runTrial) {
        simulator_t sim;
        simulator_init(&sim);
        sim.dt = 0.02;
        const double K = (Koverride > 0) ? Koverride : 0.2;
        const double T = (Toverride > 0) ? Toverride : 8.0;
        if (!pole_placement_ok(K, T)) {
            fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
            simulator_free(&sim);
            return 2;
        }
        const double sec = (secOverride > 0) ? secOverride : 300.0;
        const double speedKn = (speedOverride >= 0) ? speedOverride : 10.0;
        /* dz/phiz/cycles 显式展开 C++ 默认参数 (20.0, 20.0, 4) */
        trial_result_t r = simulator_run_ident_trial(&sim, K, T, speedKn, sec, 20.0, 20.0, 4);
        const double errK = (r.Khat - K) / K * 100.0;
        const double errT = (r.That - T) / T * 100.0;
        printf("Z形辨识试验: K=%.3f→K̂=%.4f (%+.1f%%)  T=%.1f→T̂=%.2f (%+.1f%%)  valid=%d  用时 %.0fs\n",
               K, r.Khat, errK, T, r.That, errT, (int)r.identValid, r.trialSec);
        printf("增益: 试验前 Kp=%.2f Kd=%.2f → 试验后 Kp=%.4f Kd=%.4f  applied=%d\n",
               r.KpOld, r.KdOld, r.KpNew, r.KdNew, (int)r.applied);
        if (outPath && *outPath) { ioOk = simulator_export_last_csv(&sim, outPath); if (ioOk) printf("CSV 导出: %s\n", outPath); }
        /* PASS：收官应用成功 + 辨识误差 ≤25%（与 --ident 容差一致） */
        const bool ok = r.applied && fabs(errK) <= 25.0 && fabs(errT) <= 25.0;
        /* 时限耗尽仍未收官（状态停在 RUNNING）= 时长不足以完成规定试验，判 INVALID；
         * 收官但检查失败（FAILED）仍是 FAIL */
        const bool timeout = !r.applied
            && autopilot_core_ident_trial_state(&sim.ap) == IDENT_TRIAL_RUNNING;
        printf("%s\n", timeout ? "INVALID" : ok ? "PASS" : "FAIL");
        simulator_free(&sim);
        return !ioOk ? 3 : timeout ? 2 : ok ? 0 : 1;
    }

    /* --tune 跑自动调参收敛试验（R1 全链路：RLS 辨识 → 极点配置基线 → ESC 窗口寻优） */
    if (runTuneMode) {
        simulator_t sim;
        simulator_init(&sim);
        sim.dt = 0.02;
        const double K = (Koverride > 0) ? Koverride : 0.2;
        const double T = (Toverride > 0) ? Toverride : 8.0;
        if (!pole_placement_ok(K, T)) {
            fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
            simulator_free(&sim);
            return 2;
        }
        const double sec = (secOverride > 0) ? secOverride : 1200.0;
        const double speedKn = (speedOverride >= 0) ? speedOverride : 10.0;
        /* --leg 覆盖，缺省按 4T 与 4/(ζωn) 自适应（让每段航向基本到达参考值） */
        const double leg = (legOverride > 0) ? legOverride : simulator_auto_leg_sec(&sim, T);
        tune_result_t r = simulator_run_tune_convergence(&sim, K, T, speedKn, sec, leg);
        printf("调参收敛: K=%.2f/T=%.1f v=%.1fkn %gs leg=%gs\n", K, T, speedKn, sec, leg);
        printf("  辨识: K̂=%.4f (%.1f%%), T̂=%.4f (%.1f%%), valid=%d\n",
               r.Khat, (r.Khat - K) / K * 100.0, r.That, (r.That - T) / T * 100.0,
               (int)r.identValid);
        printf("  基线: %s (t=%.0fs)  增益 Kp %.4f→%.4f  Kd %.4f→%.4f\n",
               r.baselineEstablished ? "建立" : "未建立", r.baselineSec,
               r.Kp0, r.KpFinal, r.Kd0, r.KdFinal);
        /* 末3窗散布判据（原 IIFE lambda；winCount>=4 短电路保护，等价于 settles_count>=4） */
        int last3Plateau = 0;
        if (r.settles_count >= 4) {
            const tune_settle_t* sv = r.settles;
            const double jA = sv[r.settles_count - 3].Jwindow;
            const double jB = sv[r.settles_count - 2].Jwindow;
            const double jC = sv[r.settles_count - 1].Jwindow;
            double jMin = jA < jB ? jA : jB;
            double jMax = jA > jB ? jA : jB;
            jMin = jMin < jC ? jMin : jC;
            jMax = jMax > jC ? jMax : jC;
            last3Plateau = (jMin > 0.0 && (jMax - jMin) / jMin <= 0.10) ? 1 : 0;
        }
        printf("  ESC: 窗口数=%d  J %.1f→%.1f  末3窗散布≤10%%=%d  stable=%d  converged=%d\n",
               r.winCount, r.Jfirst, r.Jlast, last3Plateau,
               (int)r.stable, (int)r.converged);
        if (outPath && *outPath) {
            ioOk = simulator_export_tune_csv(&sim, &r, outPath);
            if (ioOk) printf("CSV 导出: %s\n", outPath);
        }
        {
            printf("%s: %s; accepted=%llu reverted=%llu\n", simulator_status_name(r.status), r.reason,
                   (unsigned long long)r.acceptedWindows, (unsigned long long)r.revertedWindows);
            const int rc = !ioOk ? 3 : r.status == SIM_INVALID ? 2 : r.converged ? 0 : 1;
            tune_result_free(&r);
            simulator_free(&sim);
            return rc;
        }
    }

    /* --esc 跑 ESC 长期场景 */
    if (runEscMode) {
        simulator_t sim;
        simulator_init(&sim);
        sim.dt = 0.02;
        double K = (Koverride > 0) ? Koverride : 0.2;
        double T = (Toverride > 0) ? Toverride : 8.0;
        if (!pole_placement_ok(K, T)) {
            fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
            simulator_free(&sim);
            return 2;
        }
        /* 默认 480 s：辨识收敛（约 1~2 min）+ 基线建立后再留数个 60 s ESC 评估窗口 */
        double sec = (secOverride > 0) ? secOverride : 480.0;
        /* Z 形参考翻转周期（每段参考航向维持时间）：--leg 覆盖，缺省按 4T 与 4/(ζωn) 自适应 */
        double leg = (legOverride > 0) ? legOverride : simulator_auto_leg_sec(&sim, T);
        esc_result_t r = simulator_run_esc(&sim, K, T, speedOverride >= 0 ? speedOverride : 10.0, sec, leg);
        printf("ESC 长期: Kp %.4f→%.4f Kd %.4f→%.4f | 辨识 K=%.4f (真值 %.2f) T=%.4f (真值 %.2f) valid=%d | baseline=%d(t=%.0fs) moved=%d stable=%d | leg=%gs\n",
               r.Kp0, r.KpFinal, r.Kd0, r.KdFinal,
               r.Khat, K, r.That, T, r.identValid ? 1 : 0,
               r.baselineEstablished ? 1 : 0, r.baselineSec,
               r.gainsMoved ? 1 : 0, r.stable ? 1 : 0, leg);
        /* PASS：辨识收敛且物理合理 + 基线建立（ESC 真正启动过）+ 增益确实移动 + 数值稳定有界
         * 任一不满足即 FAIL——ESC 从未启动时增益与初值逐位相同，moved=0，必然 FAIL */
        bool ok = r.status == SIM_PASS;
        printf("%s: %s; settled=%llu accepted=%llu reverted=%llu centerKp=%.6f centerKd=%.6f tolerance=%.2f\n",
               simulator_status_name(r.status), r.reason, (unsigned long long)r.settledWindows,
               (unsigned long long)r.acceptedWindows, (unsigned long long)r.revertedWindows,
               r.KpCenter, r.KdCenter, r.modelTolerance);
        if (outPath && *outPath) { ioOk = simulator_export_last_csv(&sim, outPath); if (ioOk) printf("CSV 导出: %s\n", outPath); }
        simulator_free(&sim);
        return !ioOk ? 3 : r.status == SIM_INVALID ? 2 : ok ? 0 : 1;
    }

    /* --validate 跑全验证矩阵 + 实时性测量 */
    if (runValidateMode) {
        /* 本模式跑内置船参/海况矩阵（下表），船参覆盖 flag 曾被静默忽略；
         * 与其对全部工况套用同一覆盖值使矩阵失真，不如入口显式拒绝 */
        if (Koverride > 0.0 || Toverride > 0.0 || speedOverride >= 0.0
            || seaOverride >= 0 || hasDistOverride) {
            fprintf(stderr, "INVALID: --validate 使用内置船参/海况矩阵，不接受 --K/--T/--speed/--sea/--dist 覆盖\n");
            return 2;
        }
        double sec = (secOverride > 0) ? secOverride : 120.0;
        printf("%-22s %8s %8s %8s %8s %8s %10s %s\n",
               "case","overshoot","settle","ess1σ","bias","freq","maxStepμs","PASS");
        bool allPass = true;
        bool anyInvalid = false;
        /* 典型 + 边界船参，无干扰/有干扰（带干扰工况用海况 1 基准扰动幅值） */
        const struct { const char* name; double K, T; bool dist; } vs[] = {
            {"typical_nodist", 0.2, 8.0, false},
            {"typical_dist",   0.2, 8.0, true},
            {"fast_nodist",    0.5, 3.0, false},
            {"slow_nodist",    0.1, 20.0, false},
        };
        for (size_t vi = 0; vi < sizeof(vs) / sizeof(vs[0]); ++vi) {
            /* 每次新建仿真器以隔离状态 */
            simulator_t s;
            simulator_init(&s);
            s.plantKind = plantMmg ? PLANT_MMG : PLANT_NOMOTO;
            s.dt = 0.02;
            validation_result_t r = simulator_run_validation(&s, vs[vi].K, vs[vi].T, 10.0,
                                                             vs[vi].dist ? 1 : 0, 30.0,
                                                             vs[vi].dist, sec);
            printf("%-22s %7.2f%% %7.2fs %7.3f %7.3f %7.2f %9.1f %s\n",
                   vs[vi].name, r.overshootPct, r.settlingTime, r.ess1Sigma, r.essBias,
                   r.rudderFreq, r.maxStepMicros, simulator_status_name(r.status));
            if (plantMmg) printf("  mmg: plantStep max=%.1fμs\n", r.maxPlantMicros);
            if (r.status == SIM_INVALID) { anyInvalid = true; printf("  reason: %s\n", r.reason); }
            if (outPath && *outPath) {
                char* p = suffix_path(outPath, vs[vi].name);
                const bool exported = simulator_export_last_csv(&s, p);
                ioOk = exported && ioOk;
                if (exported) printf("CSV 导出: %s\n", p);
                free(p);
            }
            if (!r.pass) allPass = false;
            simulator_free(&s);
        }
        printf("%s\n", anyInvalid ? "INVALID" : allPass ? "ALL PASS" : "SOME FAIL");
        return !ioOk ? 3 : anyInvalid ? 2 : allPass ? 0 : 1;
    }

    /* --maneuver <name> 跑六机动形态场景 */
    if (runManeuverMode) {
        simulator_t sim;
        simulator_init(&sim);
        sim.plantKind = plantMmg ? PLANT_MMG : PLANT_NOMOTO;
        sim.dt = 0.02;
        double K = (Koverride > 0) ? Koverride : 0.2;
        double T = (Toverride > 0) ? Toverride : 8.0;
        if (!plantMmg && !pole_placement_ok(K, T)) {
            fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
            simulator_free(&sim);
            return 2;
        }
        /* MMG（KVLCC2 模型尺度）响应慢于 nomoto 典型船：缺省时长加倍，
         * 保证机动序列在时长内真实执行完毕（--seconds 可覆盖） */
        double sec = (secOverride > 0) ? secOverride
                     : default_maneuver_sec(maneuverName) * (plantMmg ? 2.0 : 1.0);
        double speedKn = (speedOverride >= 0) ? speedOverride : 10.0;
        bool   dist = hasDistOverride ? distOverride : false;
        /* 未显式指定海况时：带干扰默认海况 1（基准扰动幅值），无干扰为 0 */
        int    seaState = (seaOverride >= 0) ? seaOverride : (dist ? 1 : 0);
        sim.enableDisturbance = dist;
        maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
        size_t legCount = 0;
        /* 原 C++ 默认参数显式展开：williamson/uTurn dMax=25.0，zigzag returnToStart=false，
         * search dMax=20.0（各序列最大 8 段，容量 32 不截断） */
        if (strcmp(maneuverName, "williamson") == 0)
            legCount = maneuver_sequencer_williamson(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 25.0);
        else if (strcmp(maneuverName, "uturn") == 0)
            legCount = maneuver_sequencer_u_turn(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, true, 25.0);
        else if (strcmp(maneuverName, "zigzag") == 0)
            legCount = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 10.0, 15.0, 3, false);
        else if (strcmp(maneuverName, "circles") == 0)
            legCount = maneuver_sequencer_circles(legs, MANEUVER_SEQUENCER_MAX_LEGS, 15.0, 360.0);
        /* 直航段时长随 T 缩放：慢船出转超调大，20 s 直航拉不回目标航向（四叶畸变），tLeg≈2.5T 才够消超调
         * 注意签名为 cloverleaf(psi0, tLeg, dMax) */
        else if (strcmp(maneuverName, "cloverleaf") == 0)
            legCount = maneuver_sequencer_cloverleaf(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0,
                                                     20.0 > 2.5 * T ? 20.0 : 2.5 * T, 20.0);
        else if (strcmp(maneuverName, "search") == 0)
            legCount = maneuver_sequencer_search(legs, MANEUVER_SEQUENCER_MAX_LEGS, 0.0, 20.0, 10.0, 4, 20.0);
        else { fprintf(stderr, "INVALID: 未知机动: %s\n", maneuverName); simulator_free(&sim); return 2; }
        maneuver_result_t r = simulator_run_maneuver(&sim, legs, legCount, K, T, speedKn, seaState, sec);
        bool ok = r.completed && r.maxRudder <= 36.0;  /* 序列真实执行完毕 + 限幅生效（含余量） */
        /* 数值有限但序列未跑完 = 时长不足以完成规定机动，判 INVALID（与 esc/tune 口径对齐）；
         * 数值发散（非有限）仍是 FAIL */
        const bool incomplete = !r.completed && isfinite(r.maxHeading) && isfinite(r.maxRudder);
        printf("机动 %-12s K=%.2f T=%.2f v=%.1fkn sea=%d dist=%d: completed=%d seqDone=%d maxH=%.1f° maxR=%.1f° %s\n",
               maneuverName, K, T, speedKn, seaState, (int)dist,
               r.completed, r.seqDone, r.maxHeading, r.maxRudder,
               incomplete ? "INVALID" : ok ? "PASS" : "FAIL");
        if (outPath && *outPath) { ioOk = simulator_export_last_csv(&sim, outPath); if (ioOk) printf("CSV 导出: %s\n", outPath); }
        simulator_free(&sim);
        return !ioOk ? 3 : incomplete ? 2 : ok ? 0 : 1;
    }

    const scenario_t* targets[3];  /* 指向 matrix 条目；最多为全矩阵 */
    size_t targetsCount = 0;
    if (runAll) {
        for (size_t i = 0; i < matrixCount; ++i) targets[targetsCount++] = &matrix[i];
    } else {
        bool found = false;
        for (size_t i = 0; i < matrixCount; ++i) {
            if (strcmp(matrix[i].name, scenarioName) == 0) {
                targets[targetsCount++] = &matrix[i]; found = true; break;
            }
        }
        if (!found) { fprintf(stderr, "INVALID: 场景未找到: %s\n", scenarioName); return 2; }
    }

    /* 默认矩阵/单场景模式读 K/T 覆盖值，入口先过极点配置门槛（--list/--validate 不在此列）;
     * MMG 模式跳过（等效 T<0 会被误拒，增益由等效桥接求解） */
    if (!plantMmg && !pole_placement_ok(Koverride > 0.0 ? Koverride : 0.2, Toverride > 0.0 ? Toverride : 8.0)) {
        fprintf(stderr, "INVALID: K/T 无法产生有限、非负的极点配置增益\n");
        return 2;
    }

    printf("%-16s %6s %6s %8s %8s %8s %8s %8s %s\n",
           "scenario", "K", "T", "overshoot", "settle", "ess1σ", "bias", "freq", "PASS");
    bool allPass = true;
    bool anyInvalid = false;
    for (size_t ti = 0; ti < targetsCount; ++ti) {
        scenario_t sc = *targets[ti];  /* 按值拷贝（同 C++ for (auto sc : targets)），覆盖量不污染矩阵 */
        if (Koverride > 0) sc.K = Koverride;
        if (Toverride > 0) sc.T = Toverride;
        if (speedOverride >= 0) sc.speedKn = speedOverride;   /* 进入增益调度查询 */
        if (seaOverride >= 0) sc.seaState = seaOverride;     /* 进入增益调度查询 + 扰动强度 */
        if (secOverride > 0) sc.totalSec = secOverride;

        simulator_t sim;
        simulator_init(&sim);
        sim.plantKind = plantMmg ? PLANT_MMG : PLANT_NOMOTO;
        sim.plant.K = sc.K;
        sim.plant.T = sc.T;
        sim.dt = 0.02;
        if (hasDistOverride) sim.enableDisturbance = distOverride;
        sim_result_t r = simulator_run_step(&sim, sc.speedKn, sc.seaState, sc.stepDeg,
                                            sc.holdSec, sc.totalSec);

        printf("%-16s %6.2f %6.2f %7.2f%% %7.2fs %7.3f %7.3f %7.2f %s\n",
               sc.name, sc.K, sc.T,
               r.overshootPct, r.settlingTime, r.ess1Sigma, r.essBias, r.rudderFreq,
               simulator_status_name(r.status));
        if (r.status == SIM_INVALID) { anyInvalid = true; printf("  reason: %s\n", r.reason); }
        if (!r.pass) allPass = false;

        if (outPath && *outPath) {
            /* 原逻辑：p = outPath，多场景时在末个 '.' 前插入 "_" + 场景名 */
            char* p = (targetsCount > 1) ? suffix_path(outPath, sc.name) : NULL;
            const bool exported = simulator_export_csv(&sim, &r, p ? p : outPath);
            ioOk = exported && ioOk;
            if (exported) printf("CSV 导出: %s\n", p ? p : outPath);
            free(p);
        }
        sim_result_free(&r);
        simulator_free(&sim);
    }
    printf("%s\n", anyInvalid ? "INVALID" : allPass ? "ALL PASS" : "SOME FAIL");
    return !ioOk ? 3 : anyInvalid ? 2 : allPass ? 0 : 1;
}
