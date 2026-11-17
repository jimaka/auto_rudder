/* simulator.h — 50 Hz 闭环 runner + 数据记录（对应开发文档 §10.2）
 *
 * C 移植说明（原 C++ 类 ar::sim::Simulator，namespace ar::sim 取消）：
 *   类 Simulator → simulator_t，方法 → simulator_<snake_case>(self, ...)；
 *   嵌套结果结构 Sample/SimResult/IdentResult/EscResult/TuneSample/TuneResult/
 *   ManeuverResult/TrialResult/ValidationResult → sample_t/sim_result_t/
 *   ident_result_t/esc_result_t/tune_sample_t/tune_result_t/maneuver_result_t/
 *   trial_result_t/validation_result_t（结构字段名全部保留原名）；
 *   TuneResult::settles 元素原同为 TuneSample，按仿真层契约另设别名
 *   tune_settle_t（与 tune_sample_t 同一类型）；
 *   std::vector<Sample> → malloc/realloc 动态数组（指针 + Count + Cap 三件套，
 *   堆数组结果配套 sim_result_free/tune_result_free，simulator_t 自有缓冲
 *   lastSamples 配套 simulator_free，调用方负责释放）；
 *   std::string 路径 → const char*；std::chrono 单拍计时 → <time.h> clock()
 *   （仅用于耗时显示）；两个 exportCsv 重载合并为 simulator_export_csv
 *   （数组版改为内部函数 simulator_export_samples_csv_）；
 *   C 无默认实参：run_esc/run_tune_convergence 的 legSec、run_ident_trial 的
 *   dz/phiz/cycles 均需调用方显式给出（原默认值 legSec=0.0、dz=20.0、
 *   phiz=20.0、cycles=4）。
 *   注意：simulator_t 内含堆缓冲，初始化后请勿按值复制（浅拷贝会双重释放）；
 *   各 run* 入口复位植物与辨识器（调参器经 set_tuner_params 复位），
 *   同一 simulator_t 可连续跑多场独立试验，不带入上一场状态。
 * C99 header-only：全部函数为 static inline。
 */
#ifndef SIMULATOR_H
#define SIMULATOR_H

#include "nomoto_plant.h"     /* 同目录（原 "nomoto_plant.hpp"） */
#include "mmg_plant.h"        /* 同目录：MMG 三自由度被控对象（阶段一新增） */
#include "disturbances.h"     /* 同目录（原 "disturbances.hpp"） */
#include <autopilot_core.h>   /* include 路径由编译命令 -I 提供（原 ar_headers INTERFACE 目标） */
#include <tuner_debug_api.h>  /* 仿真遥测只读快照，不调用调试写接口 */
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <limits.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 采样行（原 struct Sample，字段名保持原样；u/v/x/y/nps 为 MMG 植物扩展列，
 * nomoto 模式下恒为 0 且不写出 CSV——见 simulator_export_samples_csv_） */
typedef struct {
    double t;
    double psi, psiRef, rudderCmd, rudderAct, rate, err;
    double Kp, Kd;
    int    mode;
    double u, v, x, y, nps;  /* MMG 扩展状态（m/s, m/s, m, m, rps） */
} sample_t;

/* 被控对象选择（--plant nomoto|mmg；默认 nomoto 行为逐字节不变） */
typedef enum { PLANT_NOMOTO = 0, PLANT_MMG = 1 } plant_kind_t;

typedef enum { SIM_INVALID, SIM_PASS, SIM_FAIL } sim_status_t;

static inline const char* simulator_status_name(sim_status_t status) {
    return status == SIM_PASS ? "PASS" : status == SIM_FAIL ? "FAIL" : "INVALID";
}

/* 检查后再做浮点到整数转换；零拍、非有限及超出 int 的时间均不可执行。 */
static inline bool simulator_step_count(double seconds, double dt, int* count) {
    double steps;
    if (!isfinite(seconds) || !isfinite(dt) || seconds <= 0.0 || dt <= 0.0) return false;
    steps = seconds / dt;
    if (!isfinite(steps) || steps < 1.0 || steps > INT_MAX) return false;
    *count = (int)steps;
    return true;
}

/* 左右换舵：零点不覆盖最近非零符号，不混入同侧舵面运动反转。 */
static inline void simulator_count_reversal(double cmd, int* lastSign, int* count) {
    const int sign = cmd > 0.0 ? 1 : cmd < 0.0 ? -1 : 0;
    if (sign == 0) return;
    if (*lastSign != 0 && sign != *lastSign) ++*count;
    *lastSign = sign;
}

/* 仿真也必须消费 Core 的有效性，不能把首次无有效命令的占位值当作舵令。 */
static inline double simulator_control_step_(autopilot_core_t* ap,
                                               const sensor_input_t* sensor, double dt) {
    const autopilot_output_t out = autopilot_core_step_checked(ap, sensor, dt);
#ifdef AR_SIM_STEP_OBSERVER
    AR_SIM_STEP_OBSERVER(ap, sensor, dt, &out);
#endif
    return out.valid && out.status == AP_CONTROL_OK ? out.rudderCmdDeg : NAN;
}

/* 阶跃场景结果（原 struct SimResult，字段名保持原样） */
typedef struct {
    sample_t* samples;       /* 原 std::vector<Sample> samples */
    size_t    samples_count;
    size_t    samples_cap;
    /* 指标 */
    double overshootPct;     /* 超调百分比 */
    double settlingTime;     /* 5% 调节时间 (s) */
    double ess1Sigma;        /* 稳态误差 1σ (deg) */
    double essBias;          /* 稳态误差偏置 |mean| (deg)——PD 无积分，恒风下存在系统性偏置 */
    double rudderFreq;       /* 操舵频次 (次/分钟) */
    bool   pass;
    sim_status_t status;
    const char* reason;
} sim_result_t;

/* 无有效观测时默认为 INVALID；NaN 指标表示未知，不能冒充零误差。 */
static inline void sim_result_init(sim_result_t* r) {
    r->samples      = NULL;
    r->samples_count = 0;
    r->samples_cap   = 0;
    r->overshootPct = NAN;
    r->settlingTime = NAN;
    r->ess1Sigma    = NAN;
    r->essBias      = NAN;
    r->rudderFreq   = NAN;
    r->pass         = false;
    r->status       = SIM_INVALID;
    r->reason       = "missing or incomplete step observations";
}

/* 释放堆数组（原 vector 析构）；调用方负责 */
static inline void sim_result_free(sim_result_t* r) {
    free(r->samples);
    r->samples      = NULL;
    r->samples_count = 0;
    r->samples_cap   = 0;
}

/* 动态数组 push（原 std::vector::push_back，容量倍增）。
 * OOM 时丢弃该样本并返回 false（原 C++ 抛 bad_alloc 中止；正常运行不会触发） */
static inline bool simulator_sample_push_(sample_t** arr, size_t* count, size_t* cap,
                                          const sample_t* s) {
    if (*count >= *cap) {
        const size_t ncap = (*cap == 0) ? 64 : (*cap * 2);
        sample_t* p = (sample_t*)realloc(*arr, ncap * sizeof(sample_t));
        if (p == NULL) {
#ifdef AR_SIM_ALLOCATION_FAILURE
            AR_SIM_ALLOCATION_FAILURE();
#endif
            return false;
        }
        *arr = p;
        *cap = ncap;
    }
    (*arr)[*count] = *s;
    ++(*count);
    return true;
}

/* double 动态数组 push（原 std::vector<double>::push_back），语义同上 */
static inline bool simulator_double_push_(double** arr, size_t* count, size_t* cap, double v) {
    if (*count >= *cap) {
        const size_t ncap = (*cap == 0) ? 64 : (*cap * 2);
        double* p = (double*)realloc(*arr, ncap * sizeof(double));
        if (p == NULL) {
#ifdef AR_SIM_ALLOCATION_FAILURE
            AR_SIM_ALLOCATION_FAILURE();
#endif
            return false;
        }
        *arr = p;
        *cap = ncap;
    }
    (*arr)[*count] = v;
    ++(*count);
    return true;
}

/* 仿真器（原 class Simulator，公开字段名保持原样） */
typedef struct {
    nomoto_plant_t  plant;
    mmg_plant_t     mmg;            /* MMG 植物实例（plantKind==PLANT_MMG 时生效） */
    plant_kind_t    plantKind;      /* 默认 PLANT_NOMOTO */
    disturbances_t  dist;
    autopilot_core_t ap;
    double dt;                      /* = 0.02，50 Hz */
    int    recordEvery;             /* = 1，每 N 拍记录一次 */
    bool   usePolePlacementGains;   /* = true，用已知 K/T 极点配置增益（M1 验证 PD 本身） */
    double zetaTarget;              /* = 0.85 */
    double wnTarget;                /* = 0.25 */
    bool   enableDisturbance;       /* = false，M1 纯阶跃验证关闭干扰；带干扰场景另开 */

    /* 最近一次运行的采样（所有 run* 模式均填充，供导出 CSV/可视化）
     * （原 std::vector<Sample> lastSamples） */
    sample_t* lastSamples;
    size_t    lastSamplesCount;
    size_t    lastSamplesCap;
} simulator_t;

/* 原默认构造：各成员默认初始化 */
static inline void simulator_init(simulator_t* self) {
    nomoto_plant_init(&self->plant, 0.2, 8.0);  /* 原默认 K=0.2, T=8.0 */
    {
        /* MMG 植物默认装 KVLCC2 参数集（plantKind 仍默认 nomoto，不影响既有路径） */
        mmg_params_t mp;
        mmg_params_kvlcc2(&mp);
        mmg_plant_init(&self->mmg, &mp, mp.u0, mp.nps0);
    }
    self->plantKind = PLANT_NOMOTO;
    disturbances_init(&self->dist);
    autopilot_core_init(&self->ap);
    self->dt = 0.02;                    /* 50 Hz */
    self->recordEvery = 1;              /* 每 N 拍记录一次 */
    self->usePolePlacementGains = true; /* 用已知 K/T 极点配置增益（M1 验证 PD 本身） */
    self->zetaTarget = 0.85;
    self->wnTarget   = 0.25;
    self->enableDisturbance = false;    /* M1 纯阶跃验证关闭干扰；带干扰场景另开 */
    self->lastSamples      = NULL;
    self->lastSamplesCount = 0;
    self->lastSamplesCap   = 0;
}

/* 释放 simulator_t 自有堆缓冲 lastSamples */
static inline void simulator_free(simulator_t* self) {
    free(self->lastSamples);
    self->lastSamples      = NULL;
    self->lastSamplesCount = 0;
    self->lastSamplesCap   = 0;
}

/* Z 形参考翻转周期的自适应缺省：每段参考航向维持时间需让航向基本到达参考值，
 * 取开环调节时间 4T 与闭环调节时间 4/(ζωn) 的较大者（run_esc/run_tune_convergence
 * 的 legSec ≤ 0 时启用）。固定小值会让 RLS 只观测到初始瞬态，K̂/T̂ 系统性偏大。 */
static inline double simulator_auto_leg_sec(const simulator_t* self, double T) {
    const double openLoop = 4.0 * T;
    const double closedLoop = 4.0 / (self->zetaTarget * self->wnTarget);
    return openLoop > closedLoop ? openLoop : closedLoop;
}

static inline bool simulator_valid_run_(const simulator_t* self, double K, double T,
                                         double speed, double seconds) {
    int steps;
    double kp, kd;
    if (!simulator_step_count(seconds, self->dt, &steps) || self->recordEvery < 1
        || !isfinite(K) || K <= 0.0 || !isfinite(T) || T < self->dt
        || !isfinite(speed) || speed < 0.0 || speed > 100.0
        || !isfinite(self->zetaTarget) || self->zetaTarget <= 0.0
        || !isfinite(self->wnTarget) || self->wnTarget <= 0.0) return false;
    kp = self->wnTarget * self->wnTarget * T / K;
    kd = (2.0 * self->zetaTarget * self->wnTarget * T - 1.0) / K;
    return isfinite(kp) && kp > 0.0 && isfinite(kd) && kd >= 0.0;
}

/* 每场试验入口的公共复位：植物回零位、辨识器清空——复用 simulator_t 时不得把
 * 上一场的船态或辨识模型带入下一场试验（调参器经 set_tuner_params 复位；
 * 辨识器无对应自动路径，与 start_identify_trial 的既有做法对齐）。 */
static inline void simulator_reset_trial_(simulator_t* self) {
    nomoto_plant_reset(&self->plant, 0.0);
    mmg_plant_reset(&self->mmg, 0.0);
    nomoto_identifier_reset(&self->ap.identifier_);
}

/* ---- 植物分发层（尾随下划线 = 内部助手；nomoto 分支直读原字段，零开销零变化） ---- */

static inline double simulator_plant_step_(simulator_t* self, double cmd,
                                           double dt, double disturb) {
    if (self->plantKind == PLANT_MMG)
        return mmg_plant_step_disturb(&self->mmg, cmd, dt, disturb);
    return nomoto_plant_step_disturb(&self->plant, cmd, dt, disturb);
}

static inline double simulator_plant_psi_(const simulator_t* self) {
    return self->plantKind == PLANT_MMG ? mmg_plant_psi_deg(&self->mmg)
                                        : self->plant.psi_;
}

static inline double simulator_plant_rate_(const simulator_t* self) {
    return self->plantKind == PLANT_MMG ? mmg_plant_rate_deg_s(&self->mmg)
                                        : self->plant.r_;
}

static inline double simulator_plant_rudder_(const simulator_t* self) {
    return self->plantKind == PLANT_MMG ? mmg_plant_rudder_deg(&self->mmg)
                                        : self->plant.delta_act_;
}

/* 填充采样行扩展列：MMG 填实际状态，nomoto 填 0（不写出 CSV，仅内存占位） */
static inline void simulator_plant_fill_ext_(const simulator_t* self, sample_t* sm) {
    if (self->plantKind == PLANT_MMG) {
        sm->u = mmg_plant_u_mps(&self->mmg);
        sm->v = mmg_plant_v_mps(&self->mmg);
        sm->x = mmg_plant_x_m(&self->mmg);
        sm->y = mmg_plant_y_m(&self->mmg);
        sm->nps = mmg_plant_nps(&self->mmg);
    } else {
        sm->u = 0.0; sm->v = 0.0; sm->x = 0.0; sm->y = 0.0; sm->nps = 0.0;
    }
}

/* MMG 参数变体选择：--K/--T 三档映射（0.5/3→fast，0.1/20→slow，其余→KVLCC2 基准），
 * 与 scenarios.h 默认矩阵三档一一对应（方案 §5.2/§6.1） */
static inline void simulator_mmg_select_(simulator_t* self, double K, double T) {
    mmg_params_t mp;
    if (self->plantKind != PLANT_MMG) return;
    if (K == 0.5 && T == 3.0) mmg_params_kvlcc2_fast(&mp);
    else if (K == 0.1 && T == 20.0) mmg_params_kvlcc2_slow(&mp);
    else mmg_params_kvlcc2(&mp);
    self->mmg.p = mp;
    mmg_plant_reset(&self->mmg, 0.0);
}

/* 闭环增益求解：nomoto 用传入 K/T 极点配置（数值与既有序列逐位一致）；
 * MMG 用等效桥接值 |K|,|T|（KVLCC2 为弱不稳定船、等效 T<0，取绝对值得正增益族，
 * 闭环由 PD 自身镇定——方案 §4.4/§6.2 口径） */
static inline bool simulator_gains_for_plant_(const simulator_t* self, double K, double T,
                                              double* Kp, double* Kd) {
    if (self->plantKind == PLANT_MMG) {
        double ek, et;
        if (!mmg_nomoto_equivalent(&self->mmg.p, self->mmg.p.u0, &ek, &et)) return false;
        K = fabs(ek); T = fabs(et);
    }
    *Kp = self->wnTarget * self->wnTarget * T / K;
    *Kd = (2.0 * self->zetaTarget * self->wnTarget * T - 1.0) / K;
    return isfinite(*Kp) && *Kp > 0.0 && isfinite(*Kd) && *Kd >= 0.0;
}

/* tStepSec：实际阶跃施加时刻；stepDeg 是参考变化量，允许非零初始参考。
 * 完整采样覆盖 [0,totalSec)，时标为每拍起点。稳态区间为最后 20 秒。
 * 原 errSteady 参数保留作源码兼容，指标改为从完整采样统一计算。 */
static inline void simulator_compute_metrics(sim_result_t* res, double stepDeg,
                                             double tStepSec, double totalSec,
                                             int dirChanges,
                                             const double* errSteady, size_t errSteadyCount) {
    size_t i, postCount = 0, steadyCount = 0;
    double peak = 0.0, lastExit = tStepSec, mean = 0.0, var = 0.0;
    const double band = 0.05 * fabs(stepDeg);
    const double eps = 1e-8;
    double dt, target = 0.0;
    bool haveTarget = false;
    (void)errSteady; (void)errSteadyCount; /* 兼容原调用签名，指标统一从完整采样计算。 */
    res->pass = false;
    res->status = SIM_INVALID;
    res->reason = "missing or incomplete step observations";
    if (res->samples_count < 2 || !isfinite(stepDeg) || fabs(stepDeg) <= 1e-9
        || !isfinite(tStepSec) || !isfinite(totalSec) || tStepSec < 0.0
        || totalSec - tStepSec < 20.0 - eps || dirChanges < 0) return;
    dt = res->samples[1].t - res->samples[0].t;
    if (!isfinite(dt) || dt <= 0.0
        || fabs(res->samples[0].t) > eps
        || fabs(res->samples[res->samples_count - 1].t + dt - totalSec) > eps) return;
    for (i = 0; i < res->samples_count; ++i) {
        const sample_t* row = &res->samples[i];
        if (!isfinite(row->t) || !isfinite(row->psi) || !isfinite(row->psiRef)
            || !isfinite(row->rudderCmd) || !isfinite(row->rudderAct)
            || !isfinite(row->rate) || !isfinite(row->err)
            || !isfinite(row->Kp) || !isfinite(row->Kd)
            || (i && fabs(row->t - res->samples[i-1].t - dt) > eps)) {
            res->reason = "nonfinite data or incomplete sampling";
            return;
        }
        if (row->t + eps < tStepSec) continue;
        if (!haveTarget) {
            /* 至少包含阶跃前一拍，且记录中的参考变化与场景一致。
             * ±180° 阶跃的回绕符号有歧义（最短角差恒报 +180），与归一化后的 stepDeg 比较。 */
            if (i == 0 || fabs(row->t - tStepSec) > eps
                || fabs(ar_angle_diff_deg(row->psiRef, res->samples[i-1].psiRef)
                        - ar_normalize_angle_deg(stepDeg)) > eps) return;
            target = row->psiRef;
            haveTarget = true;
        }
        if (fabs(ar_angle_diff_deg(row->psiRef, target)) > eps) {
            res->reason = "multiple reference changes in step observations";
            return;
        }
        ++postCount;
        /* 以实际阶跃方向和幅度计算，支持负阶跃及非零初始参考。 */
        {
            const double excursion = (stepDeg > 0.0 ? 1.0 : -1.0)
                                   * ar_angle_diff_deg(row->psi, target);
            if (excursion > peak) peak = excursion;
        }
        if (fabs(row->err) > band) lastExit = row->t;
        if (row->t + eps >= totalSec - 20.0) { mean += row->err; ++steadyCount; }
    }
    if (!postCount || steadyCount < 2) return;
    mean /= steadyCount;
    for (i = 0; i < res->samples_count; ++i) {
        const sample_t* row = &res->samples[i];
        if (row->t + eps >= totalSec - 20.0) var += (row->err - mean) * (row->err - mean);
    }
    res->overshootPct = peak / fabs(stepDeg) * 100.0;
    /* 仿真结束仍在带外即未调节，不能把截断时长当作已调节时间。 */
    res->settlingTime = fabs(res->samples[res->samples_count-1].err) > band
                      ? INFINITY : fmax(0.0, lastExit - tStepSec);
    res->ess1Sigma = sqrt(var / steadyCount);
    res->essBias = fabs(mean);
    res->rudderFreq = dirChanges * 60.0 / totalSec;
    res->pass = res->overshootPct <= 10.0 && res->settlingTime <= 30.0
             && res->ess1Sigma <= 1.0 && res->essBias <= 1.0 && res->rudderFreq <= 6.0;
    res->status = res->pass ? SIM_PASS : SIM_FAIL;
    res->reason = res->pass ? "metrics within limits" : "performance limits exceeded";
}

/* 跑一次阶跃场景：总时长 totalSec 内先保持 holdSec，再施加 stepDeg 阶跃。
 * 返回堆数组结果，调用方用毕 sim_result_free() */
static inline sim_result_t simulator_run_step(simulator_t* self, double speedKn, int seaState,
                                              double stepDeg, double holdSec, double totalSec) {
    sim_result_t res;
    sim_result_init(&res);
    self->lastSamplesCount = 0;  /* 原 lastSamples.clear()（保留容量，下同） */
    if (!simulator_valid_run_(self, self->plant.K, self->plant.T, speedKn, totalSec)
        || !isfinite(holdSec) || holdSec < self->dt || holdSec >= totalSec
        || !isfinite(stepDeg) || fabs(stepDeg) > 180.0 || fabs(stepDeg) < 1e-9
        || seaState < 0 || seaState > 3) {
        res.reason = "invalid step parameters";
        return res;
    }
    autopilot_core_set_mode(&self->ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&self->ap, 0.0);
    if (self->plantKind == PLANT_MMG)
        simulator_mmg_select_(self, self->plant.K, self->plant.T);  /* K/T 三档→变体映射 */
    simulator_reset_trial_(self);

    /* 用已知 K/T 极点配置增益安装调度表（覆盖全速段与全部海况行，
     * 避免按海况查询无匹配行时回退到默认增益 Kp=1/Kd=0.5）
     * MMG 模式：增益由等效桥接 |K|,|T| 求解（simulator_gains_for_plant_） */
    if (self->usePolePlacementGains) {
        double Kp, Kd;
        if (!simulator_gains_for_plant_(self, self->plant.K, self->plant.T, &Kp, &Kd)) {
            res.reason = "mmg equivalent K/T unavailable or degenerate gains";
            return res;
        }
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp, Kd},
                                    {0.0, 100.0, 1, Kp, Kd},
                                    {0.0, 100.0, 2, Kp, Kd},
                                    {0.0, 100.0, 3, Kp, Kd}};
        /* 调度表拒绝非法增益（如 Kd<0）时失败可见，不静默沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 4)) {
            res.reason = "gain schedule rejected pole placement gains";
            return res;
        }
    }
    /* 扰动幅值按场景海况缩放（未启用扰动时无副作用） */
    disturbances_set_sea_state(&self->dist, seaState);
    /* M1 阶段禁用自动优化（P3/P6 未修，辨识器未收敛会给出坏增益覆盖调度表） */
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = -1.0;  /* 任意正船速都去激活 */
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }

    {
        const int totalSteps = (int)(totalSec / self->dt);
        const int holdSteps  = (int)(holdSec / self->dt);
        const int stepStep   = holdSteps;  /* 阶跃施加时刻 */

        int lastRudderSign = 0;
        int dirChanges = 0;
        double* errSteady = NULL;  /* 原 std::vector<double> errSteady */
        size_t errSteadyCount = 0, errSteadyCap = 0;
        int k;

        for (k = 0; k < totalSteps; ++k) {
            double t = k * self->dt;
            sensor_input_t s;
            double cmd;
            if (k == stepStep) autopilot_core_set_heading_ref(&self->ap, stepDeg);

            s.headingDeg = self->enableDisturbance
                         ? disturbances_noisy_heading(&self->dist, simulator_plant_psi_(self))
                         : simulator_plant_psi_(self);
            s.rateDegS   = self->enableDisturbance
                         ? disturbances_noisy_rate(&self->dist, simulator_plant_rate_(self))
                         : simulator_plant_rate_(self);
            s.rudderDeg  = simulator_plant_rudder_(self);
            s.speedKn    = speedKn;
            s.seaState   = seaState;

            cmd = simulator_control_step_(&self->ap, &s, self->dt);
            simulator_plant_step_(self, cmd, self->dt,
                                  self->enableDisturbance
                                  ? disturbances_disturb_angle(&self->dist, t) : 0.0);

            {
                sample_t sm;
                sm.t = t;
                sm.psi = simulator_plant_psi_(self);
                sm.psiRef = (k >= stepStep) ? stepDeg : 0.0;
                sm.rudderCmd = cmd;
                sm.rudderAct = simulator_plant_rudder_(self);
                sm.rate = simulator_plant_rate_(self);
                sm.err = ar_angle_diff_deg(sm.psiRef, sm.psi);
                sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
                sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
                sm.mode = (int)autopilot_core_mode(&self->ap);
                simulator_plant_fill_ext_(self, &sm);
                if (simulator_sample_push_(&res.samples, &res.samples_count,
                                           &res.samples_cap, &sm))
                    simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                           &self->lastSamplesCap, &sm);
            }

            simulator_count_reversal(cmd, &lastRudderSign, &dirChanges);

            /* 阶跃后稳态段（最后 20 s）收集误差 */
            if (k > totalSteps - (int)(20.0 / self->dt) && k >= stepStep) {
                const double e = ar_angle_diff_deg(k >= stepStep ? stepDeg : 0.0,
                                                   simulator_plant_psi_(self));
                simulator_double_push_(&errSteady, &errSteadyCount, &errSteadyCap, e);
            }
        }

        simulator_compute_metrics(&res, stepDeg, holdSteps * self->dt, totalSteps * self->dt, dirChanges,
                                  errSteady, errSteadyCount);
        /* MMG 模式（方案 §6.2 门禁档）：性能指标只记录不设门限，
         * PASS = 全程数值有限（INVALID 口径不变），闭环性能待增益标定成熟后升档 */
        if (self->plantKind == PLANT_MMG && res.status != SIM_INVALID) {
            res.pass = isfinite(simulator_plant_psi_(self))
                    && isfinite(simulator_plant_rate_(self)) && !self->mmg.fault_;
            res.status = res.pass ? SIM_PASS : SIM_FAIL;
            res.reason = res.pass ? "mmg gate: finite closed-loop run"
                                  : "mmg gate: non-finite state or plant fault";
        }
        free(errSteady);
    }
    return res;
}

/* 原 void exportCsv(const std::vector<Sample>&, const std::string&)
 * （内部函数，数组版 CSV 导出）
 * kind==PLANT_NOMOTO 时表头与行格式与既有基线逐字节一致（11 列）；
 * PLANT_MMG 时列尾追加 u,v,x,y,nps（16 列，绘图工具按列名取数天然兼容） */
static inline bool simulator_export_samples_csv_(const sample_t* samples, size_t count,
                                                 const char* path, plant_kind_t kind) {
    FILE* f = fopen(path, "w");
    size_t i;
    if (!f) {
        fprintf(stderr, "警告: 无法写入 CSV 文件: %s\n", path);
        return false;
    }
    if (kind == PLANT_MMG)
        fprintf(f, "index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode,"
                   "u,v,x,y,nps\n");
    else
        fprintf(f, "index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode\n");
    for (i = 0; i < count; ++i) {
        const sample_t* s = &samples[i];
        if (kind == PLANT_MMG)
            fprintf(f, "%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,"
                       "%.17g,%.17g,%.17g,%.17g,%.17g\n",
                    i, s->t, s->psi, s->psiRef, s->rudderCmd, s->rudderAct,
                    s->rate, s->err, s->Kp, s->Kd, s->mode,
                    s->u, s->v, s->x, s->y, s->nps);
        else
            fprintf(f, "%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n",
                    i, s->t, s->psi, s->psiRef, s->rudderCmd, s->rudderAct,
                    s->rate, s->err, s->Kp, s->Kd, s->mode);
    }
    {
        bool ok = ferror(f) == 0;
        if (fflush(f) != 0) ok = false;
        if (fclose(f) != 0) ok = false;
        if (!ok) fprintf(stderr, "错误: CSV 写入失败: %s\n", path);
        return ok;
    }
}

/* 原 void exportCsv(const SimResult&, const std::string&)
 * self 允许为 NULL（test_simulation_metrics 夹具直调），NULL 按 PLANT_NOMOTO 处理 */
static inline bool simulator_export_csv(const simulator_t* self, const sim_result_t* r,
                                        const char* path) {
    return simulator_export_samples_csv_(r->samples, r->samples_count, path,
                                         (self && self->plantKind == PLANT_MMG)
                                         ? PLANT_MMG : PLANT_NOMOTO);
}

/* 导出最近一次运行的采样（适用于 ident/esc/maneuver/validation 等不返回 sim_result_t 的模式） */
static inline bool simulator_export_last_csv(simulator_t* self, const char* path) {
    return simulator_export_samples_csv_(self->lastSamples, self->lastSamplesCount, path,
                                         self->plantKind);
}

/* RLS 闭环辨识场景：用 Z 形舵角激励辨识器，验证收敛到真值
 * 返回 (Khat, That, valid)（原嵌套 struct IdentResult） */
typedef struct {
    double Khat, That;
    bool   valid, excited;
} ident_result_t;

static inline ident_result_t simulator_run_ident(simulator_t* self, double K, double T,
                                                 double speedKn, double totalSec) {
    ident_result_t r;
    int k;
    memset(&r, 0, sizeof r);
    if (!simulator_valid_run_(self, K, T, speedKn, totalSec)) return r;
    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    self->lastSamplesCount = 0;
    autopilot_core_set_mode(&self->ap, AP_MODE_MANUAL);  /* 手动注入舵角激励 */
    /* 用极点配置增益保持闭环稳定的同时叠加 Z 形 */
    {
        double Kp, Kd;
        if (!simulator_gains_for_plant_(self, K, T, &Kp, &Kd)) return r;
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp, Kd}};
        /* 调度表拒绝非法增益时失败可见（valid=false），不沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 1)) return r;
    }
    /* 启用自动优化路径让辨识器运行 */
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = 100.0;  /* 始终启用 */
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }

    {
        const int totalSteps = (int)(totalSec / self->dt);
        /* Z 形激励：每 10 s 翻转一次 ±20° */
        for (k = 0; k < totalSteps; ++k) {
            double t = k * self->dt;
            double zDelta = ((int)(t / 10.0) % 2 == 0) ? 20.0 : -20.0;
            sensor_input_t s;
            double cmd;
            s.headingDeg = simulator_plant_psi_(self);
            s.rateDegS   = simulator_plant_rate_(self);
            s.rudderDeg  = simulator_plant_rudder_(self);
            s.speedKn    = speedKn;
            s.seaState   = 0;
            /* 手动模式：直接把 zDelta 作为舵指令注入（绕过 PD）
             * 但 autopilot MANUAL 返回 0，所以用 AUTO_HEADING + 大幅航向阶跃等效激励 */
            autopilot_core_set_mode(&self->ap, AP_MODE_AUTO_HEADING);
            autopilot_core_set_heading_ref(&self->ap, zDelta * 5);  /* 大幅航向目标产生大舵角 */
            cmd = simulator_control_step_(&self->ap, &s, self->dt);
            simulator_plant_step_(self, cmd, self->dt, 0.0);
            if (k % self->recordEvery == 0) {
                sample_t sm; sm.t = t; sm.psi = simulator_plant_psi_(self);
                sm.psiRef = zDelta * 5; sm.rudderCmd = cmd;
                sm.rudderAct = simulator_plant_rudder_(self);
                sm.rate = simulator_plant_rate_(self);
                sm.err = ar_angle_diff_deg(sm.psiRef, sm.psi);
                sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
                sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
                sm.mode = (int)autopilot_core_mode(&self->ap);
                simulator_plant_fill_ext_(self, &sm);
                simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                       &self->lastSamplesCap, &sm);
            }
        }
    }
    r.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
    r.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
    r.valid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
    r.excited = nomoto_identifier_excited(autopilot_core_identifier(&self->ap));
    return r;
}

/* ESC 长期场景：Z 形航向参考激励 → RLS 辨识收敛 → 极点配置建立基线 → ESC 窗口调参
 * 激励设计：辨识器按 1 s 节拍采样，激励门为 |δ|>3° 且 (|r|>0.5°/s 或 |dr|>0.2°/s²)。
 *   旧 ±10°/30 s 阶跃 max|r|≈1.1°/s，1 s 差分后绝大多数样本过不了门，
 *   辨识只收到少量有偏样本 → 收敛到非物理值 → valid()=false → 基线永不建立
 *   → ESC 从不启动，而旧场景只查有界性仍打印 PASS（假阳性）。
 *   现改用海试辨识常用的 Z 形 ±40° 参考（物理合理），摆向期间 |r| 与
 *   |dr| 持续过门，辨识器在 ~1 min 内收敛到真实 K/T 附近。
 *   翻转周期 legSec ≤ 0 时按 simulator_auto_leg_sec(T)=max(4T, 4/(ζωn)) 自适应
 *   （可用 --leg 覆盖）。
 * （原嵌套 struct EscResult） */
typedef struct {
    double Kp0, Kd0;              /* 调度表基线增益（起点） */
    double KpFinal, KdFinal;      /* 结束时实际增益 */
    double Khat, That;            /* 辨识器最终 K/T 估计 */
    bool   identValid;            /* 结束时辨识结果物理合理 */
    bool   baselineEstablished;   /* 观测到极点配置/ESC 接管增益 */
    double baselineSec;           /* 首次观测到接管的时刻（未接管为 -1） */
    bool   gainsMoved;            /* 增益相对起点移动超过阈值 */
    bool   stable;                /* 增益与船态有限且有界 */
    uint64_t settledWindows, acceptedWindows, revertedWindows;
    double KpCenter, KdCenter;
    double modelTolerance;        /* K/T 相对误差上限，与 tune 场景统一 */
    sim_status_t status;
    const char* reason;
} esc_result_t;

static inline esc_result_t simulator_run_esc(simulator_t* self, double K, double T,
                                             double speedKn, double totalSec, double legSec) {
    esc_result_t r;
    double curRef;
    double KpFinal, KdFinal;
    bool   baselineSeen = false;
    double baselineSec  = -1.0;
    uint64_t settledStart, acceptedStart, revertedStart;
    bool finite = true;
    int k;
    int checkedLegSteps;
    memset(&r, 0, sizeof r);
    r.status = SIM_INVALID;
    r.reason = "invalid ESC parameters";
    r.modelTolerance = 0.25;
    if (!simulator_valid_run_(self, K, T, speedKn, totalSec)) return r;
    if (legSec <= 0.0) legSec = simulator_auto_leg_sec(self, T);
    if (!simulator_step_count(legSec, self->dt, &checkedLegSteps)) return r;
    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    self->lastSamplesCount = 0;
    autopilot_core_set_mode(&self->ap, AP_MODE_AUTO_HEADING);
    /* 用极点配置增益作调度表基线 */
    {
        double Kp0, Kd0;
        if (!simulator_gains_for_plant_(self, K, T, &Kp0, &Kd0)) {
            r.reason = "gain schedule rejected pole placement gains";
            return r;
        }
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp0, Kd0}};
        /* 调度表拒绝非法增益时失败可见（INVALID），不沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 1)) {
            r.reason = "gain schedule rejected pole placement gains";
            return r;
        }
        KpFinal = Kp0; KdFinal = Kd0;
        r.Kp0 = Kp0; r.Kd0 = Kd0;
    }
    /* Z 形（zigzag）航向参考：每 legSec 在 ±refAmp 间翻转，全程确定性激励
     * legSec ≤ 0 时按 simulator_auto_leg_sec(T) 自适应，保证每段维持时间足够航向到达参考值 */
    {
        const double refAmp = 40.0;  /* deg */
        const double refAmpCalm = 15.0;  /* deg，阶段 2（ESC 寻优）摆幅，见下注 4) */
        int legSteps, totalSteps;
        if (legSec <= 0.0) legSec = simulator_auto_leg_sec(self, T);

        /* 启用自动优化 */
        {
            auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
            tp.highSpeedDeactivateKn = 100.0;
            /* ESC 实验优化（仅本试验参数，不改算法缺省）：
             *  1) 评估窗口取 2 个完整 zigzag 周期（=4 段）：每窗激励组成一致，
             *     消除 J 拍频；zigzag 基频落在 2 周/窗（方波谐波在 6、10… 周/窗），
             *     与 1 周/窗的载波正交——窗口若取 1 个 zigzag 周期，激励基频与
             *     载波同频，解调梯度被激励污染（实测方向错误、沿梯度上坡）。
             *  2) 载波每窗恰好一个整周期（ω=2π/windowSec），解调无频谱泄漏；
             *     HPF 转角取载波频率的 1/3 以下（tau=0.5·windowSec），否则衰减
             *     并旋转载波分量（缺省 tau=5s 对 0.049 rad/s 载波衰减 ~4 倍）；
             *     LPF 取半窗长做梯度平滑。
             *  3) 结构化激励下指令响应的误差摆动会被振荡检测器当作闭环振荡
             *     （实测峰-峰 7~11° > 缺省 oscMax=5°），导致稳定门每窗回退、
             *     增益冻结；无扰动仿真放宽 oscMax，由 ζ/ωn 代数条件把关。
             *  4) 两阶段激励：基线建立前 ±refAmp 充分激励辨识；建基线后降为
             *     ±refAmpCalm——大幅值 Z 形让舵饱和，ITAE 只奖励"更快"，ESC 会
             *     把增益推到 ζ 安全边界并反复回退锯齿；小摆幅下代价对超调/振荡
             *     敏感，才存在内部最优点。 */
            tp.windowSec = 4.0 * legSec;
            tp.escFreq   = 2.0 * 3.14159265358979323846 / tp.windowSec;
            tp.escHPFtau = 0.5 * tp.windowSec;
            tp.escLPFtau = 0.5 * tp.windowSec;
            tp.oscMax    = 20.0;
            autopilot_core_set_tuner_params(&self->ap, &tp);
        }
        {
            const tuner_debug_snapshot_t snap = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
            settledStart = snap.settledWindows;
            acceptedStart = snap.acceptedWindows;
            revertedStart = snap.revertedWindows;
        }
        legSteps  = (int)(legSec / self->dt);
        totalSteps = (int)(totalSec / self->dt);
        curRef = refAmp;
        autopilot_core_set_heading_ref(&self->ap, curRef);

        for (k = 0; k < totalSteps; ++k) {
            double t = k * self->dt;
            sensor_input_t s;
            double cmd;
            if (k > 0 && k % legSteps == 0) {
                curRef = (curRef > 0.0 ? -1.0 : 1.0) * (baselineSeen ? refAmpCalm : refAmp);
                autopilot_core_set_heading_ref(&self->ap, curRef);
            }
            s.headingDeg = simulator_plant_psi_(self);
            s.rateDegS   = simulator_plant_rate_(self);
            s.rudderDeg  = simulator_plant_rudder_(self);
            s.speedKn    = speedKn;
            s.seaState   = 0;
            cmd = simulator_control_step_(&self->ap, &s, self->dt);
            simulator_plant_step_(self, cmd, self->dt, 0.0);
            finite = finite && isfinite(cmd) && isfinite(simulator_plant_psi_(self))
                     && isfinite(simulator_plant_rate_(self));
            KpFinal = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
            KdFinal = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
            /* 基线建立观测（R1：AutoTuner 提供 auto_tuner_baseline_established() 只读 getter，
             * 替代旧版"增益偏离调度表值 1e-9 反推内部状态"的迂回断言） */
            if (!baselineSeen && auto_tuner_baseline_established(autopilot_core_tuner(&self->ap))) {
                baselineSeen = true;
                baselineSec  = t;
            }
            if (k % self->recordEvery == 0) {
                sample_t sm; sm.t = t; sm.psi = simulator_plant_psi_(self);
                sm.psiRef = curRef; sm.rudderCmd = cmd;
                sm.rudderAct = simulator_plant_rudder_(self);
                sm.rate = simulator_plant_rate_(self);
                sm.err = ar_angle_diff_deg(curRef, sm.psi);
                sm.Kp = KpFinal; sm.Kd = KdFinal;
                sm.mode = (int)autopilot_core_mode(&self->ap);
                simulator_plant_fill_ext_(self, &sm);
                simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                       &self->lastSamplesCap, &sm);
            }
        }
    }
    r.KpFinal = KpFinal; r.KdFinal = KdFinal;
    r.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
    r.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
    r.identValid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
    r.baselineEstablished = baselineSeen;
    r.baselineSec = baselineSec;
    /* 仅供显示基线接管+载波的总变化，不能用于证明 ESC 窗口已执行。 */
    r.gainsMoved = (fabs(KpFinal - r.Kp0) > 0.01 * r.Kp0)
                || (fabs(KdFinal - r.Kd0) > 0.01 * r.Kd0);
    /* 稳定性：增益与船态有限、Kp 不发散（沿用原有界判据精神，Kd 同法） */
    r.stable = finite && isfinite(KpFinal) && isfinite(KdFinal)
            && isfinite(simulator_plant_psi_(self)) && isfinite(simulator_plant_rate_(self))
            && KpFinal > 0.0 && KpFinal < r.Kp0 * 5.0
            && KdFinal >= 0.0 && KdFinal < r.Kd0 * 5.0;
    {
        const tuner_debug_snapshot_t snap = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
        r.settledWindows = snap.settledWindows - settledStart;
        r.acceptedWindows = snap.acceptedWindows - acceptedStart;
        r.revertedWindows = snap.revertedWindows - revertedStart;
        r.KpCenter = snap.curKp;
        r.KdCenter = snap.curKd;
    }
    if (!finite) { r.reason = "nonfinite control or plant data"; return r; }
    if (r.settledWindows == 0) { r.reason = "no complete ESC window"; return r; }
    r.status = r.identValid && r.baselineEstablished && r.stable
            && fabs(r.Khat - K) / K <= r.modelTolerance
            && fabs(r.That - T) / T <= r.modelTolerance ? SIM_PASS : SIM_FAIL;
    r.reason = r.status == SIM_PASS ? "ESC executed; model within tolerance"
                                  : "ESC stability or model accuracy limits exceeded";
    return r;
}

/* ==================== 自动调参收敛试验（RLS → 极点配置 → ESC 全链路） ====================
 * 与 run_esc 同激励（Z 形 ±40° 参考，legSec 缺省自适应），但记录更丰富的收敛轨迹：
 *   每拍：实际施加增益（含载波）、去载波持久增益、辨识 K̂/T̂、valid/baseline；
 *   每次 ESC 窗口结算：遥测中的完整窗口 J、结算前后增益。
 * 用途：输出收敛效果图 + 收敛判据（J 平台、K̂/T̂ 收敛、数值有界）。
 * （原嵌套 struct TuneSample） */
typedef struct {
    double t;
    double psi, psiRef, rudderCmd, rudderAct;
    double rate, err;
    double Kp, Kd;             /* PD 实际增益（含 ESC 扰动载波） */
    double KpCenter, KdCenter; /* 去载波持久增益（增益所有权投影） */
    double Khat, That;         /* 辨识估计 */
    bool   identValid;
    bool   baseline;
    double Jwindow;            /* 本拍结算的窗口 J（非结算拍为 0） */
    int    winIndex;           /* 已结算窗口序号（自基线建立后计数） */
    double currentJ;           /* 本拍结束后尚未结算的窗口代价 */
    tuner_debug_snapshot_t esc;/* 实际梯度/上窗代价；不是由增益差分反推 */
} tune_sample_t;

/* 窗口结算事件行元素类型（原与 TuneSample 同一类型；按仿真层契约另设别名） */
typedef tune_sample_t tune_settle_t;

/* （原嵌套 struct TuneResult） */
typedef struct {
    tune_sample_t* samples;    /* 每 1 s 采样行（原 std::vector<TuneSample>） */
    size_t samples_count;
    size_t samples_cap;
    tune_settle_t* settles;    /* 窗口结算事件行（原 std::vector<TuneSample>） */
    size_t settles_count;
    size_t settles_cap;
    double Kp0, Kd0;           /* 调度表起点增益 */
    double KpFinal, KdFinal;
    double Khat, That;
    bool   identValid;
    bool   baselineEstablished;
    double baselineSec;        /* = -1.0 */
    int    winCount;
    double Jfirst, Jlast;
    bool   converged;          /* 收敛判据，见 simulator_run_tune_convergence 内注释 */
    bool   stable;             /* 全程数值有限且有界 */
    uint64_t acceptedWindows, revertedWindows;
    sim_status_t status;
    const char* reason;
} tune_result_t;

/* 原 TuneResult 默认成员初始化（baselineSec=-1.0，其余为 0/false，堆数组为空） */
static inline void tune_result_init(tune_result_t* r) {
    r->samples = NULL;  r->samples_count = 0;  r->samples_cap = 0;
    r->settles = NULL;  r->settles_count = 0;  r->settles_cap = 0;
    r->Kp0 = 0.0; r->Kd0 = 0.0;
    r->KpFinal = 0.0; r->KdFinal = 0.0;
    r->Khat = 0.0;  r->That = 0.0;
    r->identValid = false;
    r->baselineEstablished = false;
    r->baselineSec = -1.0;
    r->winCount = 0;
    r->Jfirst = 0.0; r->Jlast = 0.0;
    r->converged = false;
    r->stable = false;
    r->acceptedWindows = 0; r->revertedWindows = 0;
    r->status = SIM_INVALID;
    r->reason = "insufficient complete ESC windows";
}

/* 释放堆数组（原 vector 析构）；调用方负责 */
static inline void tune_result_free(tune_result_t* r) {
    free(r->samples);
    free(r->settles);
    r->samples = NULL;  r->samples_count = 0;  r->samples_cap = 0;
    r->settles = NULL;  r->settles_count = 0;  r->settles_cap = 0;
}

/* tune_sample_t 动态数组 push（原 std::vector<TuneSample>::push_back）；
 * tune_settle_t 为其别名，settles 数组共用本函数 */
static inline bool simulator_tune_sample_push_(tune_sample_t** arr, size_t* count, size_t* cap,
                                               const tune_sample_t* s) {
    if (*count >= *cap) {
        const size_t ncap = (*cap == 0) ? 64 : (*cap * 2);
        tune_sample_t* p = (tune_sample_t*)realloc(*arr, ncap * sizeof(tune_sample_t));
        if (p == NULL) {
#ifdef AR_SIM_ALLOCATION_FAILURE
            AR_SIM_ALLOCATION_FAILURE();
#endif
            return false;
        }
        *arr = p;
        *cap = ncap;
    }
    (*arr)[*count] = *s;
    ++(*count);
    return true;
}

/* legSec：Z 形参考翻转周期 (s)。≤ 0 时按 simulator_auto_leg_sec(T) 自适应（推荐）：
 * 每段维持时间需让航向基本到达参考值，否则 RLS 只观测到初始瞬态，
 * K̂/T̂ 系统性偏大（收敛试验用例 8）；慢船（T 大）尤为明显。
 * 返回堆数组结果，调用方用毕 tune_result_free() */
static inline tune_result_t simulator_run_tune_convergence(simulator_t* self, double K, double T,
                                                           double speedKn, double totalSec,
                                                           double legSec) {
    tune_result_t r;
    const double refAmp = 40.0;
    const double refAmpCalm = 15.0;  /* deg，基线建立后的 ESC 寻优摆幅（run_esc 注 4） */
    double Kp0, Kd0;
    int legSteps, totalSteps, recEvery;
    double curRef;
    bool baselineSeen = false;
    int  winIndex = 0;
    double Jpre = 0.0;
    double KpPre, KdPre;
    bool finite = true;
    int k;
    int checkedLegSteps;
    uint64_t previousSettled = 0;
    tune_result_init(&r);
    if (!simulator_valid_run_(self, K, T, speedKn, totalSec)
        || self->dt > 1.0) { r.reason = "invalid tune parameters"; return r; }
    if (legSec <= 0.0) legSec = simulator_auto_leg_sec(self, T);
    if (!simulator_step_count(legSec, self->dt, &checkedLegSteps)) {
        r.reason = "invalid reference leg duration";
        return r;
    }

    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    self->lastSamplesCount = 0;
    autopilot_core_set_mode(&self->ap, AP_MODE_AUTO_HEADING);
    if (!simulator_gains_for_plant_(self, K, T, &Kp0, &Kd0)) {
        r.reason = "gain schedule rejected pole placement gains";
        return r;
    }
    {
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp0, Kd0}};
        /* 调度表拒绝非法增益时失败可见（INVALID），不沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 1)) {
            r.reason = "gain schedule rejected pole placement gains";
            return r;
        }
    }
    if (legSec <= 0.0) legSec = simulator_auto_leg_sec(self, T);
    /* ESC 实验优化（仅本试验参数，不改算法缺省）：窗口对齐 zigzag 周期、
     * 载波每窗一个整周期、结构化激励下放宽 oscMax 由 ζ/ωn 代数条件把关
     * （依据见 simulator_run_esc 同名段注） */
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = 100.0;   /* 始终启用（速度门控不在本试验考察范围） */
        tp.windowSec = 4.0 * legSec;
        tp.escFreq   = 2.0 * 3.14159265358979323846 / tp.windowSec;
        tp.escHPFtau = 0.5 * tp.windowSec;
        tp.escLPFtau = 0.5 * tp.windowSec;
        tp.oscMax    = 20.0;
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }

    legSteps  = (int)(legSec / self->dt);
    totalSteps = (int)(totalSec / self->dt);
    recEvery  = (int)(1.0 / self->dt);  /* 每 1 s 记录一行 */
    curRef = refAmp;
    autopilot_core_set_heading_ref(&self->ap, curRef);

    r.Kp0 = Kp0; r.Kd0 = Kd0;
    KpPre = Kp0; KdPre = Kd0;

    for (k = 0; k < totalSteps; ++k) {
        const double t = k * self->dt;
        sensor_input_t s;
        double cmd;
        double Jpost;
        double KpPost, KdPost;
        tuner_debug_snapshot_t snapshot;
        bool settledThisStep;
        if (k > 0 && k % legSteps == 0) {
            curRef = (curRef > 0.0 ? -1.0 : 1.0) * (baselineSeen ? refAmpCalm : refAmp);
            autopilot_core_set_heading_ref(&self->ap, curRef);
        }
        s.headingDeg = simulator_plant_psi_(self);
        s.rateDegS   = simulator_plant_rate_(self);
        s.rudderDeg  = simulator_plant_rudder_(self);
        s.speedKn    = speedKn;
        s.seaState   = 0;

        /* 结算前只记录中心增益；完整窗口 J 在真实事件后从 lastJ 读取。 */
        {
            const gain_command_t gpre = auto_tuner_current_gains(autopilot_core_tuner(&self->ap));
            KpPre = gpre.Kp; KdPre = gpre.Kd;
        }
        cmd = simulator_control_step_(&self->ap, &s, self->dt);
        simulator_plant_step_(self, cmd, self->dt, 0.0);

        /* 基线建立事件 */
        if (!baselineSeen && auto_tuner_baseline_established(autopilot_core_tuner(&self->ap))) {
            baselineSeen = true;
            r.baselineSec = t;
        }
        /* 真实结算计数是事件来源；清窗、暂停、基线重建不再冒充窗口结算。 */
        Jpost = auto_tuner_compute_j(autopilot_core_tuner(&self->ap));
        snapshot = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
        settledThisStep = snapshot.settledWindows > previousSettled;
        previousSettled = snapshot.settledWindows;
        KpPost = KpPre; KdPost = KdPre;
        {
            const gain_command_t gpost = auto_tuner_current_gains(autopilot_core_tuner(&self->ap));
            KpPost = gpost.Kp; KdPost = gpost.Kd;
        }
        if (settledThisStep) {
            tune_sample_t se;  /* 原 TuneSample 默认成员初始化：未赋值字段为 0 */
            memset(&se, 0, sizeof se);
            Jpre = snapshot.lastJ;
            se.t = t;
            se.KpCenter = KpPre; se.KdCenter = KdPre;
            se.Jwindow  = Jpre;
            se.winIndex = ++winIndex;
            se.Kp = KpPost; se.Kd = KdPost;   /* 结算后持久增益 */
            se.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
            se.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
            se.identValid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
            se.baseline = true;
            se.currentJ = Jpost;
            se.esc = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
            simulator_tune_sample_push_(&r.settles, &r.settles_count, &r.settles_cap, &se);
            if (winIndex == 1) { r.Jfirst = Jpre; }
            r.Jlast = Jpre;
        }

        /* 每 1 s 采样行 */
        if (k % recEvery == 0) {
            tune_sample_t sm;
            memset(&sm, 0, sizeof sm);
            sm.t = t; sm.psi = simulator_plant_psi_(self); sm.psiRef = curRef;
            sm.rudderCmd = cmd; sm.rudderAct = simulator_plant_rudder_(self);
            sm.rate = simulator_plant_rate_(self);
            sm.err = ar_angle_diff_deg(curRef, sm.psi);
            sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
            sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
            {
                const gain_command_t gc = auto_tuner_current_gains(autopilot_core_tuner(&self->ap));
                sm.KpCenter = gc.Kp; sm.KdCenter = gc.Kd;
            }
            sm.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
            sm.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
            sm.identValid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
            sm.baseline = auto_tuner_baseline_established(autopilot_core_tuner(&self->ap));
            sm.currentJ = Jpost;
            sm.esc = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
            if (settledThisStep) {  /* 结算拍：行内携带完整窗口 J */
                sm.Jwindow = Jpre;
                sm.winIndex = winIndex;
            }
            simulator_tune_sample_push_(&r.samples, &r.samples_count, &r.samples_cap, &sm);
            {
                /* 原 lastSamples.push_back({...}) 聚合初始化（逐字段赋值 + 扩展列填充） */
                sample_t ls;
                memset(&ls, 0, sizeof ls);
                ls.t = sm.t; ls.psi = sm.psi; ls.psiRef = sm.psiRef;
                ls.rudderCmd = sm.rudderCmd; ls.rudderAct = sm.rudderAct;
                ls.rate = sm.rate; ls.err = sm.err;
                ls.Kp = sm.Kp; ls.Kd = sm.Kd;
                ls.mode = (int)autopilot_core_mode(&self->ap);
                simulator_plant_fill_ext_(self, &ls);
                simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                       &self->lastSamplesCap, &ls);
            }
        }
        finite = finite && isfinite(simulator_plant_psi_(self)) && isfinite(simulator_plant_rate_(self))
                      && isfinite(cmd) && isfinite(KpPost) && isfinite(KdPost);
    }

    r.KpFinal = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;  /* 含载波；中心值取最后一次采样 */
    r.KdFinal = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
    r.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
    r.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
    r.identValid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
    r.baselineEstablished = baselineSeen;
    r.winCount = winIndex;
    r.stable = finite && r.KpFinal > 0.0 && r.KpFinal < Kp0 * 5.0
                     && r.KdFinal >= 0.0 && r.KdFinal < Kd0 * 5.0;
    {
        const tuner_debug_snapshot_t snap = tuner_debug_api_snapshot_of(autopilot_core_tuner(&self->ap));
        r.acceptedWindows = snap.acceptedWindows;
        r.revertedWindows = snap.revertedWindows;
    }
    /* 收敛判据：
     *   (a) 基线建立且辨识物理合理；
     *   (b) 基线后至少结算 4 个窗口，末 3 窗 J 相对散布 ≤ 10%（平台）；
     *   (c) 末窗 J 不劣于首窗（≤ +2%），且 K̂/T̂ 相对真值偏差 ≤ 25%；
     *   (d) 全程数值有界。 */
    if (baselineSeen && r.identValid && r.settles_count >= 4 && r.stable) {
        const tune_settle_t* sv = r.settles;
        const double Jlast3[3] = {
            sv[r.settles_count-3].Jwindow, sv[r.settles_count-2].Jwindow, sv[r.settles_count-1].Jwindow
        };
        const double jMin01 = Jlast3[0] < Jlast3[1] ? Jlast3[0] : Jlast3[1];
        const double jMax01 = Jlast3[0] > Jlast3[1] ? Jlast3[0] : Jlast3[1];
        const double jMin = jMin01 < Jlast3[2] ? jMin01 : Jlast3[2];
        const double jMax = jMax01 > Jlast3[2] ? jMax01 : Jlast3[2];
        const bool jPlateau = jMin > 0.0 && (jMax - jMin) / jMin <= 0.10;
        const bool jNotWorse = r.Jlast <= r.Jfirst * 1.02;
        const bool identClose = fabs(r.Khat - K) / K <= 0.25
                             && fabs(r.That - T) / T <= 0.25;
        r.converged = jPlateau && jNotWorse && identClose;
    }
    if (!finite) r.reason = "nonfinite control or plant data";
    else if (r.settles_count >= 4) {
        r.status = r.converged ? SIM_PASS : SIM_FAIL;
        r.reason = r.converged ? "model accuracy and window plateau within limits"
                              : "model accuracy, stability or window plateau limits exceeded";
    }
    return r;
}

/* 原 void exportTuneCsv(const TuneResult&, const std::string&) */
static inline bool simulator_export_tune_csv(const simulator_t* self, const tune_result_t* r,
                                             const char* path) {
    FILE* f;
    size_t i, idx, j;
    (void)self;
    f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "警告: 无法写入 CSV 文件: %s\n", path);
        return false;
    }
    fprintf(f, "index,t,psi,psiRef,rudderCmd,rudderAct,rate,error,Kp,Kd,"
               "KpCenter,KdCenter,Khat,That,identValid,baseline,Jwindow,winIndex,settle,"
               "currentJ,lastJ,gradKp,gradKd,hpfY,escPhase,enabled,"
               "elapsedSec,sampleCount,settledWindows,acceptedWindows,revertedWindows,"
               "lastWindowSec,lastWindowSamples,escActive,freezeReason\n");
    for (i = 0; i < r->samples_count; ++i) {
        const tune_sample_t* s = &r->samples[i];
        fprintf(f, "%zu,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,"
                   "%.6f,%.6f,%.6f,%.6f,%d,%d,%.6f,%d,%d,"
                   "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,"
                   "%.17g,%llu,%llu,%llu,%llu,%.17g,%llu,%d,%d\n",
                i, s->t, s->psi, s->psiRef, s->rudderCmd, s->rudderAct,
                s->rate, s->err, s->Kp, s->Kd, s->KpCenter, s->KdCenter,
                s->Khat, s->That, (int)s->identValid, (int)s->baseline,
                s->Jwindow, s->winIndex, 0, s->currentJ, s->esc.lastJ,
                s->esc.gradKp, s->esc.gradKd, s->esc.hpfY, s->esc.escPhase,
                (int)s->esc.enabled, s->esc.elapsedSec,
                (unsigned long long)s->esc.sampleCount,
                (unsigned long long)s->esc.settledWindows,
                (unsigned long long)s->esc.acceptedWindows,
                (unsigned long long)s->esc.revertedWindows,
                s->esc.lastWindowSec, (unsigned long long)s->esc.lastWindowSamples,
                (int)s->esc.escActive, (int)s->esc.freezeReason);
    }
    idx = r->samples_count;
    for (j = 0; j < r->settles_count; ++j) {
        const tune_settle_t* s = &r->settles[j];
        fprintf(f, "%zu,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,"
                   "%.6f,%.6f,%.6f,%.6f,%d,%d,%.6f,%d,%d,"
                   "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,"
                   "%.17g,%llu,%llu,%llu,%llu,%.17g,%llu,%d,%d\n",
                idx++, s->t, s->psi, s->psiRef, s->rudderCmd, s->rudderAct,
                s->rate, s->err, s->Kp, s->Kd, s->KpCenter, s->KdCenter,
                s->Khat, s->That, (int)s->identValid, (int)s->baseline,
                s->Jwindow, s->winIndex, 1, s->currentJ, s->esc.lastJ,
                s->esc.gradKp, s->esc.gradKd, s->esc.hpfY, s->esc.escPhase,
                (int)s->esc.enabled, s->esc.elapsedSec,
                (unsigned long long)s->esc.sampleCount,
                (unsigned long long)s->esc.settledWindows,
                (unsigned long long)s->esc.acceptedWindows,
                (unsigned long long)s->esc.revertedWindows,
                s->esc.lastWindowSec, (unsigned long long)s->esc.lastWindowSamples,
                (int)s->esc.escActive, (int)s->esc.freezeReason);
    }
    {
        bool ok = ferror(f) == 0;
        if (fflush(f) != 0) ok = false;
        if (fclose(f) != 0) ok = false;
        if (!ok) fprintf(stderr, "错误: CSV 写入失败: %s\n", path);
        return ok;
    }
}

/* 六机动形态场景：跑预置机动，验证序列在仿真时长内真实执行完毕且数值有界
 * （原嵌套 struct ManeuverResult） */
typedef struct {
    bool   completed;     /* 序列真实执行完毕且全程数值有限 */
    bool   seqDone;       /* 序列器 done() 或已进入末段保持段 */
    double maxHeading;
    double maxRudder;
} maneuver_result_t;

/* legs 由 vector 改为指针 + 段数（原 const std::vector<Leg>&） */
static inline maneuver_result_t simulator_run_maneuver(simulator_t* self,
                                                       const maneuver_leg_t* legs, size_t legCount,
                                                       double K, double T,
                                                       double speedKn, int seaState, double totalSec) {
    maneuver_result_t r;
    int k;
    int totalSteps;
    double maxH = 0.0, maxR = 0.0;
    int lastIdx;
    bool reachedFinalHold;
    /* 空序列不得 vacuously 判完成；非法参数与其他 runner 一样拒绝执行。 */
    r.completed = false; r.seqDone = false; r.maxHeading = 0.0; r.maxRudder = 0.0;
    if (legs == NULL || legCount == 0
        || !simulator_valid_run_(self, K, T, speedKn, totalSec)
        || seaState < 0 || seaState > 3) return r;
    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    self->lastSamplesCount = 0;
    autopilot_core_set_mode(&self->ap, AP_MODE_MANUAL);
    autopilot_core_start_maneuver(&self->ap, legs, legCount);
    disturbances_set_sea_state(&self->dist, seaState);
    /* 用极点配置增益（覆盖全部海况行，避免查询回退默认增益） */
    {
        double Kp, Kd;
        if (!simulator_gains_for_plant_(self, K, T, &Kp, &Kd)) return r;
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp, Kd},
                                    {0.0, 100.0, 1, Kp, Kd},
                                    {0.0, 100.0, 2, Kp, Kd},
                                    {0.0, 100.0, 3, Kp, Kd}};
        /* 调度表拒绝非法增益（如 Kd<0）时失败可见，不静默沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 4)) return r;
    }
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = -1.0;
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }

    totalSteps = (int)(totalSec / self->dt);
    for (k = 0; k < totalSteps; ++k) {
        double t = k * self->dt;
        sensor_input_t s;
        double cmd;
        double absPsi, absCmd;
        s.headingDeg = self->enableDisturbance
                     ? disturbances_noisy_heading(&self->dist, simulator_plant_psi_(self))
                     : simulator_plant_psi_(self);
        s.rateDegS   = self->enableDisturbance
                     ? disturbances_noisy_rate(&self->dist, simulator_plant_rate_(self))
                     : simulator_plant_rate_(self);
        s.rudderDeg = simulator_plant_rudder_(self); s.speedKn = speedKn; s.seaState = seaState;
        cmd = simulator_control_step_(&self->ap, &s, self->dt);
        simulator_plant_step_(self, cmd, self->dt,
                              self->enableDisturbance
                              ? disturbances_disturb_angle(&self->dist, t) : 0.0);
        absPsi = fabs(simulator_plant_psi_(self));
        absCmd = fabs(cmd);
        maxH = maxH > absPsi ? maxH : absPsi;
        maxR = maxR > absCmd ? maxR : absCmd;
        if (k % self->recordEvery == 0) {
            sample_t sm; sm.t = t; sm.psi = simulator_plant_psi_(self);
            sm.psiRef = 0.0; sm.rudderCmd = cmd;
            sm.rudderAct = simulator_plant_rudder_(self);
            sm.rate = simulator_plant_rate_(self); sm.err = 0.0;
            sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
            sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
            sm.mode = (int)autopilot_core_mode(&self->ap);
            simulator_plant_fill_ext_(self, &sm);
            simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                   &self->lastSamplesCap, &sm);
        }
    }
    r.maxHeading = maxH;
    r.maxRudder = maxR;
    /* 完成判据：机动序列在仿真时长内真实执行完毕——
     *   (a) 序列器 done()：末段触发条件已满足（zigzag/circles/cloverleaf/search 等）；
     *   (b) 或已进入末段且末段为 trigger=NONE 的保持段（williamson/uTurn 的
     *       末段 HEADING 保持永不推进，到达该段即视为完成）。
     * 若自动驾驶仪无输出，航向不变，HEADING_REACHED 触发永不满足，序列停在
     * 首段，completed=false。另要求全程数值有限（发散/NaN 判 FAIL）。 */
    lastIdx = (int)legCount - 1;
    reachedFinalHold = lastIdx >= 0
        && maneuver_sequencer_current_index(autopilot_core_sequencer(&self->ap)) == lastIdx
        && legs[legCount - 1].trigger == MANEUVER_LEG_TRIGGER_NONE;
    r.seqDone = maneuver_sequencer_done(autopilot_core_sequencer(&self->ap)) || reachedFinalHold;
    r.completed = r.seqDone && isfinite(maxH) && isfinite(maxR);
    return r;
}

/* P14：自动 Z 形辨识试验场景——从未标定增益 (1.0/0.5) 冷启动，自动执行
 *   Z 形机动，期间 1 s 节拍辨识，收官自动 极点配置→稳定检查→应用增益。
 *   调参器强制去激活（无 ESC 载波纹波），试验后增益 = 极点配置结果本身。
 * （原嵌套 struct TrialResult） */
typedef struct {
    double Khat, That;    /* 辨识结果 */
    double KpOld, KdOld;  /* 试验前增益（冷启动失谐值） */
    double KpNew, KdNew;  /* 试验后增益 */
    double trialSec;      /* 实际试验时长（收官即停） */
    bool   identValid;
    bool   applied;       /* 收官是否通过检查并应用（false=失败或超时） */
} trial_result_t;

/* C 无默认实参，原默认值 dz=20.0, phiz=20.0, cycles=4 需调用方显式给出 */
static inline trial_result_t simulator_run_ident_trial(simulator_t* self, double K, double T,
                                                       double speedKn, double maxSec,
                                                       double dz, double phiz, int cycles) {
    trial_result_t r;  /* 原默认成员初始化（trialSec 等在全循环未执行时为 0） */
    memset(&r, 0, sizeof r);
    int k;
    int totalSteps;
    /* 与其他 runner 一致：非法参数拒绝执行（结果保持全零，applied=false）。 */
    if (!simulator_valid_run_(self, K, T, speedKn, maxSec)) return r;
    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    self->lastSamplesCount = 0;
    /* 模拟未标定冷启动：调度表给保守默认增益（覆盖全海况行） */
    {
        const gain_point_t tbl[] = {{0.0, 100.0, 0, 1.0, 0.5},
                                    {0.0, 100.0, 1, 1.0, 0.5},
                                    {0.0, 100.0, 2, 1.0, 0.5},
                                    {0.0, 100.0, 3, 1.0, 0.5}};
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 4)) return r;
    }
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = -1.0;
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }
    disturbances_set_sea_state(&self->dist, 0);
    autopilot_core_start_identify_trial(&self->ap, dz, phiz, cycles);

    r.KpOld = 1.0; r.KdOld = 0.5;
    totalSteps = (int)(maxSec / self->dt);
    for (k = 0; k < totalSteps; ++k) {
        const double t = k * self->dt;
        sensor_input_t s;
        double cmd;
        s.headingDeg = simulator_plant_psi_(self); s.rateDegS = simulator_plant_rate_(self);
        s.rudderDeg = simulator_plant_rudder_(self); s.speedKn = speedKn; s.seaState = 0;
        cmd = simulator_control_step_(&self->ap, &s, self->dt);
        simulator_plant_step_(self, cmd, self->dt, 0.0);
        r.trialSec = t;
        if (k % self->recordEvery == 0) {
            sample_t sm; sm.t = t; sm.psi = simulator_plant_psi_(self);
            sm.psiRef = 0.0; sm.rudderCmd = cmd;
            sm.rudderAct = simulator_plant_rudder_(self);
            sm.rate = simulator_plant_rate_(self); sm.err = 0.0;
            sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
            sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
            sm.mode = (int)autopilot_core_mode(&self->ap);
            simulator_plant_fill_ext_(self, &sm);
            simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                   &self->lastSamplesCap, &sm);
        }
        if (autopilot_core_ident_trial_state(&self->ap) != IDENT_TRIAL_RUNNING) break;  /* 收官即停 */
    }
    r.Khat = nomoto_identifier_get_k(autopilot_core_identifier(&self->ap));
    r.That = nomoto_identifier_get_t(autopilot_core_identifier(&self->ap));
    r.identValid = nomoto_identifier_valid(autopilot_core_identifier(&self->ap));
    r.applied = (autopilot_core_ident_trial_state(&self->ap) == IDENT_TRIAL_OK);
    r.KpNew = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
    r.KdNew = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
    return r;
}

/* 全验证矩阵 + 实时性测量：跑带干扰的阶跃，测指标 + 单拍耗时
 * （原嵌套 struct ValidationResult） */
typedef struct {
    double overshootPct, settlingTime, ess1Sigma, essBias, rudderFreq;
    double maxStepMicros;   /* 控制律单拍最大耗时 (μs) */
    double maxPlantMicros;  /* 植物推进单拍最大耗时 (μs)，MMG 模式实测，nomoto 恒 0 */
    bool pass;
    sim_status_t status;
    const char* reason;
} validation_result_t;

static inline validation_result_t simulator_run_validation(simulator_t* self, double K, double T,
                                                           double speedKn, int seaState,
                                                           double stepDeg, bool withDisturbance,
                                                           double totalSec) {
    validation_result_t vr;
    sim_result_t sr;
    int k;
    int totalSteps, holdSteps;
    int lastRudderSign = 0;
    int dirChanges = 0;
    double* errSteady = NULL;  /* 原 std::vector<double> errSteady */
    size_t errSteadyCount = 0, errSteadyCap = 0;
    double maxStepMicros = 0.0;
    double maxPlantMicros = 0.0;

    memset(&vr, 0, sizeof vr);
    vr.status = SIM_INVALID;
    vr.reason = "invalid validation parameters";
    if (!simulator_valid_run_(self, K, T, speedKn, totalSec)
        || !isfinite(stepDeg) || fabs(stepDeg) < 1e-9 || fabs(stepDeg) > 180.0
        || seaState < 0 || seaState > 3) return vr;

    self->plant.K = K; self->plant.T = T;  /* 名义记录；MMG 模式映射变体 */
    if (self->plantKind == PLANT_MMG) simulator_mmg_select_(self, K, T);
    simulator_reset_trial_(self);
    autopilot_core_set_mode(&self->ap, AP_MODE_AUTO_HEADING);
    autopilot_core_set_heading_ref(&self->ap, 0.0);
    {
        double Kp, Kd;
        if (!simulator_gains_for_plant_(self, K, T, &Kp, &Kd)) {
            vr.reason = "gain schedule rejected pole placement gains";
            return vr;
        }
        const gain_point_t tbl[] = {{0.0, 100.0, 0, Kp, Kd},
                                    {0.0, 100.0, 1, Kp, Kd},
                                    {0.0, 100.0, 2, Kp, Kd},
                                    {0.0, 100.0, 3, Kp, Kd}};
        /* 调度表拒绝非法增益时失败可见（INVALID），不沿用旧表。 */
        if (!gain_schedule_set_table(autopilot_core_schedule_mut(&self->ap), tbl, 4)) {
            vr.reason = "gain schedule rejected pole placement gains";
            return vr;
        }
    }
    {
        auto_tuner_params_t tp = *auto_tuner_params(autopilot_core_tuner(&self->ap));
        tp.highSpeedDeactivateKn = -1.0;
        autopilot_core_set_tuner_params(&self->ap, &tp);
    }
    disturbances_set_sea_state(&self->dist, seaState);
    /* 注意：不写成员 enableDisturbance——本函数全程使用局部 withDisturbance，
     * 避免跨调用残留状态 */

    sim_result_init(&sr);  /* 原 SimResult sr; sr.samples.clear();（新对象 clear 为无操作） */
    self->lastSamplesCount = 0;
    totalSteps = (int)(totalSec / self->dt);
    holdSteps = (int)(10.0 / self->dt);

    for (k = 0; k < totalSteps; ++k) {
        double t = k * self->dt;
        sensor_input_t s;
        double cmd;
        double us;
        clock_t t0, t1;
        if (k == holdSteps) autopilot_core_set_heading_ref(&self->ap, stepDeg);

        s.headingDeg = withDisturbance
                     ? disturbances_noisy_heading(&self->dist, simulator_plant_psi_(self))
                     : simulator_plant_psi_(self);
        s.rateDegS   = withDisturbance
                     ? disturbances_noisy_rate(&self->dist, simulator_plant_rate_(self))
                     : simulator_plant_rate_(self);
        s.rudderDeg  = simulator_plant_rudder_(self);
        s.speedKn    = speedKn;
        s.seaState   = seaState;

        /* 实时性测量（原 std::chrono::steady_clock，C 用 clock()，仅用于耗时显示） */
        t0 = clock();
        cmd = simulator_control_step_(&self->ap, &s, self->dt);
        t1 = clock();
        us = (double)(t1 - t0) * 1000000.0 / (double)CLOCKS_PER_SEC;
        if (us > maxStepMicros) maxStepMicros = us;

        /* MMG 模式新增植物单拍耗时测量（nomoto 恒 0，不改变既有 maxStepMicros 口径） */
        {
            const clock_t tp0 = clock();
            simulator_plant_step_(self, cmd, self->dt,
                                  withDisturbance ? disturbances_disturb_angle(&self->dist, t) : 0.0);
            const clock_t tp1 = clock();
            if (self->plantKind == PLANT_MMG) {
                const double pus = (double)(tp1 - tp0) * 1000000.0 / (double)CLOCKS_PER_SEC;
                if (pus > maxPlantMicros) maxPlantMicros = pus;
            }
        }

        {
            sample_t sm; sm.t = t; sm.psi = simulator_plant_psi_(self);
            sm.psiRef = (k >= holdSteps) ? stepDeg : 0.0;
            sm.rudderCmd = cmd; sm.rudderAct = simulator_plant_rudder_(self);
            sm.rate = simulator_plant_rate_(self);
            sm.err = ar_angle_diff_deg(sm.psiRef, sm.psi);
            sm.Kp = pd_controller_params(autopilot_core_pd(&self->ap))->Kp;
            sm.Kd = pd_controller_params(autopilot_core_pd(&self->ap))->Kd;
            sm.mode = (int)autopilot_core_mode(&self->ap);
            simulator_plant_fill_ext_(self, &sm);
            if (simulator_sample_push_(&sr.samples, &sr.samples_count, &sr.samples_cap, &sm))
                simulator_sample_push_(&self->lastSamples, &self->lastSamplesCount,
                                       &self->lastSamplesCap, &sm);
        }
        simulator_count_reversal(cmd, &lastRudderSign, &dirChanges);
        if (k > totalSteps - (int)(20.0 / self->dt) && k >= holdSteps)
            simulator_double_push_(&errSteady, &errSteadyCount, &errSteadyCap,
                                   ar_angle_diff_deg(k >= holdSteps ? stepDeg : 0.0,
                                                     simulator_plant_psi_(self)));
    }
    /* 复用 simulator_compute_metrics 逻辑 */
    simulator_compute_metrics(&sr, stepDeg, holdSteps * self->dt, totalSteps * self->dt, dirChanges,
                              errSteady, errSteadyCount);
    free(errSteady);
    vr.overshootPct = sr.overshootPct;
    vr.settlingTime = sr.settlingTime;
    vr.ess1Sigma = sr.ess1Sigma;
    vr.essBias = sr.essBias;
    vr.rudderFreq = sr.rudderFreq;
    vr.maxStepMicros = maxStepMicros;
    vr.maxPlantMicros = maxPlantMicros;
    /* PASS：指标达标 + 单拍耗时 < 5 ms（50 Hz 周期 20 ms，留 4 倍余量）；
     * MMG 模式按方案 §6.2 门禁档：性能指标只记录不设门限，
     * PASS = 全程数值有限且无植物故障 + 植物单拍 < 5 ms */
    if (self->plantKind == PLANT_MMG) {
        const bool finiteRun = isfinite(simulator_plant_psi_(self))
                            && isfinite(simulator_plant_rate_(self)) && !self->mmg.fault_;
        vr.pass = finiteRun && maxStepMicros < 5000.0 && maxPlantMicros < 5000.0;
        vr.status = vr.pass ? SIM_PASS : SIM_FAIL;
        vr.reason = vr.pass ? "mmg gate: finite run, plant step within budget"
                            : "mmg gate: non-finite/fault or runtime exceeded";
    } else {
        vr.pass = sr.pass && maxStepMicros < 5000.0;
        vr.status = sr.status == SIM_INVALID ? SIM_INVALID : vr.pass ? SIM_PASS : SIM_FAIL;
        vr.reason = sr.pass && !vr.pass ? "control step runtime exceeded" : sr.reason;
    }
    sim_result_free(&sr);
    return vr;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* SIMULATOR_H */
