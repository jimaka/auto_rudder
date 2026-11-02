/* tuner_debug_api.h
 * 实船调试接口：把 AutoTuner 的每个功能以"可单独调用"的形式暴露出来。
 *
 * 设计意图：
 *   实船调试时需要绕开 tick() 的固定编排，对单一环节做激励-观测——例如只验
 *   极点配置数值、只打一拍载波看执行器响应、只喂误差看振荡检测读数、只把
 *   当前窗口的 J 读出来。本门面（facade）把 AutoTuner 的公有动作与私有机制
 *   全部摊平为独立方法，每个方法对应一个且仅一个功能，互不影响、任意顺序
 *   调用。配套命令行工具见 control/tools/tuner_debug_cli.c。
 *
 * 使用约束（与实船安全直接相关，务必遵守）：
 *   1. 本接口只用于调试/标定，不得接入正常航行控制回路——force_gains /
 *      force_baseline 旁路稳定门，正常路径的安全保证全部失效；
 *   2. 除 force_* 系列外，其余方法与其在 tick() 内部的行为逐字一致
 *      （同一内部函数、同一参数；每拍原语的解调相位与在线同因果——取实际
 *      施加的载波相位，仅时基用名义 p_.dt），观测结果可代表在线行为；
 *   3. 所有方法均无堆分配、无 IO，可在 ECU 上经串行/以太网命令通道驱动。
 *
 * C 移植说明：原 C++ 类 ar::TunerDebugApi → tuner_debug_api_t；
 * 嵌套结构 TunerDebugApi::Snapshot → tuner_debug_snapshot_t（字段名保持原样）；
 * 静态方法 snapshotOf → tuner_debug_api_snapshot_of()（直接读 auto_tuner_t 字段）；
 * 成员引用 AutoTuner& t_ → 指针 auto_tuner_t* t；
 * 原友元直访私有字段在 C 中即直接读 auto_tuner_t 字段，原调私有方法处
 * 改调 auto_tuner.h 标注"内部"的导出函数。C99 header-only：全部 static inline。
 */
#ifndef TUNER_DEBUG_API_H
#define TUNER_DEBUG_API_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "auto_tuner.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 全量快照：一次调用取全部内部状态（遥测打包用） */
typedef struct {
    /* 增益与基线 */
    double curKp, curKd;             /* 当前增益（不含载波） */
    double baselineKp, baselineKd;   /* 基线增益（回退目标） */
    double baseK, baseT;             /* 基线对应的 K/T 估计 */
    bool   baselineEstablished;
    bool   enabled;
    /* ESC 状态 */
    double escPhase;                 /* 载波相位 (rad) */
    double gradKp, gradKd;           /* LPF 后的梯度估计 */
    double lastJ;                    /* 上窗代价 */
    double hpfY;                     /* HPF 当前输出 */
    double demodKpSum, demodKdSum;   /* 本窗解调累积 */
    uint32_t demodCount;             /* 本窗已累积拍数 */
    /* 窗口与编排 */
    uint32_t winCounter;             /* 本窗已过拍数 */
    size_t   windowSamples;          /* 环形缓冲内样本数 */
    double   refAgeSec;              /* 航向参考未变累计时长 */
    /* 实测振荡 */
    double oscAmplitude;             /* 峰-峰幅值估计 (deg) */
    double elapsedSec, currentJ;      /* 完整当前窗统计，不受诊断缓存容量限制 */
    uint64_t sampleCount;
    double lastWindowSec;
    uint64_t lastWindowSamples;
    uint64_t settledWindows, acceptedWindows, revertedWindows;
    bool escActive;                  /* enabled 仅表示速度门；此字段表示实际扰动有效 */
    esc_freeze_reason_t freezeReason;
} tuner_debug_snapshot_t;

typedef struct {
    auto_tuner_t* t;
} tuner_debug_api_t;

/* 构造（对应原 explicit TunerDebugApi(AutoTuner& tuner)） */
static inline void tuner_debug_api_init(tuner_debug_api_t* self, auto_tuner_t* tuner) {
    self->t = tuner;
}

/* ==================== 状态观测（只读投影，一次调用取一类状态） ==================== */

/* 只读仿真/遥测可以接受 const 调参器，不必获取可写调试门面
 * （对应原静态方法 snapshotOf，直接读 auto_tuner_t 字段） */
static inline tuner_debug_snapshot_t tuner_debug_api_snapshot_of(const auto_tuner_t* tuner) {
    tuner_debug_snapshot_t s;
    s.curKp = tuner->cur_kp_;  s.curKd = tuner->cur_kd_;
    s.baselineKp = tuner->baseline_kp_;  s.baselineKd = tuner->baseline_kd_;
    s.baseK = tuner->base_k_;  s.baseT = tuner->base_t_;
    s.baselineEstablished = tuner->baseline_established_;
    s.enabled = tuner->enabled_;
    s.escPhase = tuner->esc_phase_;
    s.gradKp = tuner->grad_kp_;  s.gradKd = tuner->grad_kd_;
    s.lastJ = tuner->last_j_;
    s.hpfY = tuner->hpf_y_;
    s.demodKpSum = tuner->demod_kp_sum_;  s.demodKdSum = tuner->demod_kd_sum_;
    s.demodCount = tuner->demod_count_;
    s.winCounter = tuner->win_counter_;
    s.windowSamples = auto_tuner_ring_buffer_size(&tuner->window_err_);
    s.refAgeSec = tuner->ref_age_sec_;
    s.oscAmplitude = oscillation_detector_amplitude(&tuner->osc_detector_);
    s.elapsedSec = tuner->window_elapsed_sec_; s.currentJ = tuner->window_j_;
    s.sampleCount = tuner->window_sample_count_;
    s.lastWindowSec = tuner->last_window_sec_;
    s.lastWindowSamples = tuner->last_window_samples_;
    s.settledWindows = tuner->settled_windows_;
    s.acceptedWindows = tuner->accepted_windows_;
    s.revertedWindows = tuner->reverted_windows_;
    s.escActive = tuner->esc_active_; s.freezeReason = tuner->freeze_reason_;
    return s;
}
/* 全量快照：一次调用取全部内部状态（遥测打包用） */
static inline tuner_debug_snapshot_t tuner_debug_api_snapshot(const tuner_debug_api_t* self) {
    return tuner_debug_api_snapshot_of(self->t);
}
/* 当前窗口 ITAE 代价 */
static inline double tuner_debug_api_current_j(const tuner_debug_api_t* self) {
    return auto_tuner_compute_j(self->t);
}
static inline double tuner_debug_api_osc_amplitude(const tuner_debug_api_t* self) {
    return oscillation_detector_amplitude(&self->t->osc_detector_);
}

/* ==================== 层 2：极点配置与稳定门（无状态单功能） ==================== */

/* 极点配置解析解：与 auto_tuner_pole_placement 同一函数 */
static inline bool tuner_debug_api_pole_placement(const tuner_debug_api_t* self,
                                                  double K, double T, double zeta, double wn,
                                                  double* Kp, double* Kd) {
    (void)self;  /* 原 C++ 静态方法，self 仅为接口对称 */
    return auto_tuner_pole_placement(K, T, zeta, wn, Kp, Kd);
}
/* 稳定门四条件：与在线判定同一函数（oscAmplitude 由调用方给，便于注入测试值） */
static inline bool tuner_debug_api_stability_check(const tuner_debug_api_t* self,
                                                   double K, double T, double Kp, double Kd,
                                                   double oscAmplitude) {
    return auto_tuner_stability_check(self->t, K, T, Kp, Kd, oscAmplitude);
}

/* ==================== 基线管理（事件驱动，单功能） ==================== */

/* 一次性建基线（辨识试验收官语义：不做漂移检查、osc 以 0 传入、恒重锚） */
static inline bool tuner_debug_api_establish_baseline(tuner_debug_api_t* self,
                                                      double K, double T) {
    id_snapshot_t snap;
    snap.excited = true; snap.valid = true; snap.K = K; snap.T = T;
    return auto_tuner_establish_baseline(self->t, &snap);
}
/* 辨识评估原语：auto_tuner_apply_estimate 原样暴露，driftGate/forceRebase 由调用方控制 */
static inline bool tuner_debug_api_evaluate_estimate(tuner_debug_api_t* self,
                                                     double K, double T, double oscAmp,
                                                     bool driftGate, bool forceRebase) {
    return auto_tuner_apply_estimate(self->t, K, T, oscAmp, driftGate, forceRebase);
}

/* ==================== ESC 各环节（每拍/窗末原语，单功能） ==================== */

/* 只打一拍载波：对给定增益叠加 sin/cos 摄动并推进相位（等价 escDither）。
 * 返回是否真正施加：enabled_ 为假时不动作（与在线门控一致），调用方可据此
 * 区分"执行了"与"被拒绝"。 */
static inline bool tuner_debug_api_dither_once(tuner_debug_api_t* self,
                                               double* Kp, double* Kd) {
    if (!self->t->enabled_) return false;
    auto_tuner_esc_dither(self->t, Kp, Kd);
    return true;
}
/* 只喂一拍样本：成本累积 + 振荡检测（门控可选）+ 因果解调（等价 accumulate）。
 * 解调相位与 tick 同因果：已施加载波后取上一控制区间实际施加的相位
 * （applied_phase_），否则用当前 esc_phase_；时基用名义 p_.dt。
 * 返回样本是否入窗（输入非有限或 dt 非法时被丢弃，返回 false）。 */
static inline bool tuner_debug_api_accumulate_once(tuner_debug_api_t* self,
                                                   double e, double delta, bool oscEligible) {
    const uint64_t before = self->t->window_sample_count_;
    auto_tuner_accumulate_dt_(self->t, e, delta, oscEligible, self->t->p_.dt,
                              self->t->enabled_,
                              self->t->carrier_applied_ ? self->t->applied_phase_
                                                        : self->t->esc_phase_);
    return self->t->window_sample_count_ != before;
}
/* 只做一次窗末梯度结算：归一化 → LPF → 梯度下降 → 限幅 → 清窗（等价 escStep）。
 * 返回是否真正执行（enabled_ 为假时不动作）。 */
static inline bool tuner_debug_api_esc_step_once(tuner_debug_api_t* self,
                                                 double* Kp, double* Kd) {
    if (!self->t->enabled_) return false;
    auto_tuner_esc_step(self->t, Kp, Kd);
    return true;
}
/* 只做一次窗末裁决：escStep → 稳定门 → 接受/回退（等价 settleWindow_，
 * 即 tick() 每 3000 拍自动执行的那一步；辨识估计由调用方给，便于注入测试值）。
 * 返回裁决是否执行（未启用 / 无基线 / 空窗口时不动作，返回 false）；
 * 接受还是回退由快照的 acceptedWindows/revertedWindows 增量区分。 */
static inline bool tuner_debug_api_settle_window_once(tuner_debug_api_t* self,
                                                      bool idValid, double K, double T) {
    id_snapshot_t id;
    const uint64_t before = self->t->settled_windows_;
    id.excited = idValid; id.valid = idValid; id.K = K; id.T = T;
    auto_tuner_settle_window(self->t, &id);
    return self->t->settled_windows_ != before;
}
/* 只算一次更新限幅（无状态） */
static inline double tuner_debug_api_clamp_update(const tuner_debug_api_t* self,
                                                  double newVal, double oldVal) {
    return auto_tuner_clamp_update(self->t, newVal, oldVal);
}

/* ==================== 振荡检测（单功能） ==================== */

static inline void tuner_debug_api_osc_feed(tuner_debug_api_t* self, double e) {
    oscillation_detector_update(&self->t->osc_detector_, e, self->t->p_.dt);
}
static inline void tuner_debug_api_osc_reset(tuner_debug_api_t* self) {
    oscillation_detector_reset(&self->t->osc_detector_);
}

/* ==================== 回退与重锚（单功能） ==================== */

static inline void tuner_debug_api_revert_to_baseline(const tuner_debug_api_t* self,
                                                      double* Kp, double* Kd) {
    auto_tuner_revert(self->t, Kp, Kd);
}
static inline void tuner_debug_api_rebase_esc(tuner_debug_api_t* self) {
    auto_tuner_rebase_esc(self->t);
}

/* ==================== 主流程与生命周期（与在线路径同一函数） ==================== */

static inline gain_command_t tuner_debug_api_tick(tuner_debug_api_t* self,
                                                  const tuner_input_t* in) {
    return auto_tuner_tick(self->t, in);
}
static inline void tuner_debug_api_suspend(tuner_debug_api_t* self) {
    auto_tuner_suspend(self->t);
}
static inline void tuner_debug_api_reset(tuner_debug_api_t* self) {
    auto_tuner_reset(self->t);
}

/* ==================== 参数读写 ==================== */

static inline const auto_tuner_params_t* tuner_debug_api_params(const tuner_debug_api_t* self) {
    return auto_tuner_params(self->t);
}
static inline void tuner_debug_api_set_params(tuner_debug_api_t* self,
                                              const auto_tuner_params_t* p) {
    auto_tuner_set_params(self->t, p);
}

/* ==================== 强制注入（旁路稳定门，仅调试！） ==================== */

/* 直接改写当前增益——不过稳定门、不动基线。仅用于执行器响应试验等
 * 受控场景；调用方自行保证增益安全。正常航行严禁使用。 */
static inline void tuner_debug_api_force_gains(tuner_debug_api_t* self, double Kp, double Kd) {
    self->t->cur_kp_ = Kp; self->t->cur_kd_ = Kd;
}
/* 直接改写基线并置基线标志——旁路极点配置与稳定门，仅人工标定注入用。
 * 与 establish_baseline 一致同步重锚 ESC（清窗口/解调/载波因果），避免跨注入点
 * 采集的旧测量污染紧随其后的在线窗末结算。
 * 注意：不更新 base_k_/base_t_——漂移锚点保持既有值；仅在全新调参器上才为 0，
 * 此时 driftGate=true 的漂移判据会把任何 K/T 都视为超阈值漂移（分母走 floor），
 * 即下一次评估恒重基线——这是保守的安全方向，但调用方应知情。 */
static inline void tuner_debug_api_force_baseline(tuner_debug_api_t* self, double Kp, double Kd) {
    auto_tuner_set_baseline(self->t, Kp, Kd);
    self->t->cur_kp_ = Kp; self->t->cur_kd_ = Kd;
    self->t->baseline_established_ = true;
    auto_tuner_rebase_esc(self->t);
}
/* 直接改写载波相位（载波同步试验用） */
static inline void tuner_debug_api_force_esc_phase(tuner_debug_api_t* self, double phase) {
    self->t->esc_phase_ = phase;
}
/* 直接改写梯度积分器（积分器响应试验用） */
static inline void tuner_debug_api_force_gradient(tuner_debug_api_t* self, double gKp, double gKd) {
    self->t->grad_kp_ = gKp; self->t->grad_kd_ = gKd;
}
/* 直接置/清速度门控标志——dither/accumulate/escStep 等单环节调用依赖
 * enabled_，单独调试这些环节时用它绕开速度门控（不影响其他状态） */
static inline void tuner_debug_api_force_enabled(tuner_debug_api_t* self, bool en) {
    self->t->enabled_ = en;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TUNER_DEBUG_API_H */
