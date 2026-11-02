/* auto_tuner.h
 * 控制参数自动优化（对应文档 §3.10）
 *   层2 极点配置：Kp = ωn²·T / K,  Kd = (2ζωn·T - 1) / K
 *   层3 ESC 性能寻优：每拍正弦扰动注入 → 每拍因果解调（HPF→×载波）→ 窗末 LPF → 积分器
 *   §3.10.7 稳定性监控与回退
 *   P2 整改：std::deque → 固定环形数组（无堆分配，ECU 友好）；ESC 升级为标准结构
 *   P4 整改：新增 OscillationDetector（oscillation_detector_t），stabilityCheck 用实测振荡幅值
 *   P11 整改：ESC 真正注入扰动——旧实现增益在窗口内恒定且 HPF/LPF 系数用错采样周期
 *            （按 dt=0.02s 设计却每 windowSec=60s 才执行一次），梯度被衰减 2~3 个量级，
 *            调参结果与初值逐位相同。现改为：每控制拍扰动叠加 a·sin(ωt)，
 *            每拍累积 成本增量×载波（因果解调），窗末用按 windowSec 计算的 LPF
 *            平滑梯度并积分更新。
 *   P12 整改：ESC 增益所有权——仅当 K/T 估计相对基线估计漂移超阈值时才显式重基线
 *            （增益=新配置 + ESC 积分器重锚）；振荡检测仅在航向参考稳定后喂入。
 *   R1 深化：编排权从 autopilot_core 收回本模块——节拍计数、ESC 窗口、速度门控、
 *            增益所有权、漂移重基线、振荡门控全部内收。对外只剩两个动作：
 *            auto_tuner_tick()（每拍，返回本拍增益）与 auto_tuner_establish_baseline()
 *            （一次性评估并建基线，供辨识试验收官）；auto_tuner_suspend() 为唯一的
 *            模式生命周期钩子。P11/P12/P14 的 bug 全部诞生在旧编排层，本模块即为根治。
 *
 * C 移植说明：原 C++ 类 ar::AutoTuner → auto_tuner_t；
 * 嵌套类型 AutoTuner::Params → auto_tuner_params_t；IdSnapshot → id_snapshot_t；
 * TunerInput → tuner_input_t；GainCommand → gain_command_t；
 * AutoTuner::OscillationDetector → oscillation_detector_t；
 * RingBuffer<double,3000> → auto_tuner_ring_buffer_t（容量固定 AUTO_TUNER_WIN_N，无模板）。
 * 方法 → auto_tuner_<snake_case>(self, ...)，self 为首参（只读方法用 const 指针）；
 * 引用出参 → 指针；currentGains(出参) → auto_tuner_current_gains() 按值返回 gain_command_t。
 * 类内 constexpr → 宏：PI → AR_PI（angle_utils.h），kReBaseline* → AUTO_TUNER_REBASELINE_*，
 * kOscRefSettleSec → AUTO_TUNER_OSC_REF_SETTLE_SEC（数值逐字保持）。
 * C 无私有性：原 private 机制全部导出并在注释标注"内部"，供 tuner_debug_api.h 驱动
 * （原 friend 直访字段在 C 中即直接读 auto_tuner_t 字段）。
 * C99 header-only：全部函数为 static inline
 */
#ifndef AUTO_TUNER_H
#define AUTO_TUNER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "angle_utils.h"
#include "nomoto_identifier.h"  /* 沿用原 .hpp 的包含关系（快照概念上来自辨识器） */

#ifdef __cplusplus
extern "C" {
#endif

/* 环形缓冲容量：60 s / 0.02 s = 3000 点（原 RingBuffer<double, WIN_N> 的编译期容量）。
 * 仅供诊断回看最近样本；真实窗口统计（window_elapsed_sec_/window_j_ 等）与其独立，
 * 默认窗长 125.66 s 时环形数组只保留窗尾最近 60 s——回绕语义不变。 */
#define AUTO_TUNER_WIN_N 3000

/* P12 策略常量（R1 随迁，原类内 constexpr：行为不变，不新增可调面）：
 * K/T 估计相对漂移超过 25% 才显式重基线——小于该幅度时新旧极点配置差异
 * 在 ESC 自身修正能力范围内，交给 ESC 连续调参；超过则意味着船况/航速
 * 真正改变（或估计已远离早期未收敛值），必须显式重锚。 */
#define AUTO_TUNER_REBASELINE_TOL     0.25
/* 相对漂移分母下限（防早期小估计把相对偏差放大到失真；K∈(0,2]、T∈[1,60]） */
#define AUTO_TUNER_REBASELINE_K_FLOOR 0.05
#define AUTO_TUNER_REBASELINE_T_FLOOR 1.0
/* 参考稳定满 30 s 才喂入振荡检测——覆盖典型船闭环调节时间（T≤20 s 船
 * 约 4T），短于此的参考机动期间 osc 测量无效、不参与稳定门 */
#define AUTO_TUNER_OSC_REF_SETTLE_SEC 30.0

/* 辨识快照：nomoto_identifier_t 当前估计的只读投影（辨识器保持独立模块，
 * 由调用方每拍喂数据并组装快照传入，本模块不持有辨识器） */
typedef struct {
    bool   excited;  /* 最近一次 RLS 拍满足激励条件 */
    bool   valid;    /* 估计物理合理（K∈(0,2]、T∈[1,60]） */
    double K;
    double T;
} id_snapshot_t;

/* auto_tuner_tick() 每拍输入 */
typedef struct {
    double headingRefDeg;  /* 目标航向 (°)（误差与参考稳定度由本模块自算） */
    double headingDeg;     /* 实际航向 (°) */
    double rudderDeg;      /* 舵角反馈 (°) */
    double speedKn;        /* 船速 (kn)（高速去激活门控在内部判定） */
    double dt;             /* 距上次调用的真实间隔 (s) */
    double schedKp;        /* 增益调度名义值——基线未建立时直通 */
    double schedKd;
    id_snapshot_t id;      /* 辨识快照 */
} tuner_input_t;

/* auto_tuner_tick() 每拍输出：应施加到 PD 控制器的增益（已含 ESC 扰动载波） */
typedef struct {
    double Kp;
    double Kd;
    bool valid;  /* 最终增益有限且通过适用模型的检查；false 时调用方保持旧舵令 */
} gain_command_t;

typedef enum {
    ESC_FREEZE_NONE = 0,
    ESC_FROZEN_NO_BASELINE,
    ESC_FROZEN_HIGH_SPEED,
    ESC_FROZEN_SUSPENDED,
    ESC_FROZEN_NO_MODEL,
    ESC_FROZEN_ENVELOPE,
    ESC_FROZEN_UNSAFE_CENTER,
    ESC_FROZEN_INVALID_INPUT,
    ESC_FROZEN_DISABLED,
    /* 排查发现2整改：振荡超阈（osc>oscMax）——已确定性回退基线/调度值并冻结 ESC，
     * 输出保持有效（旧语义对全部候选同值否决，回退不可达，只能 UNSAFE_CENTER+invalid）。
     * 追加在枚举末尾，既有取值不变。 */
    ESC_FROZEN_OSCILLATION
} esc_freeze_reason_t;

/* P2 整改：固定容量环形数组（无堆分配）（原 RingBuffer<double, 3000>） */
typedef struct {
    double buf_[AUTO_TUNER_WIN_N];
    size_t head_;
    size_t size_;
} auto_tuner_ring_buffer_t;

typedef struct {
    /* 极点配置目标（按船速分段，见 §3.10.4） */
    double zeta;                 /* = 0.85 */
    double wn;                   /* rad/s，= 0.20 */
    /* ESC 参数（标准结构） */
    double escAmp;               /* 扰动幅值（占增益比例），= 0.05 */
    double escFreq;              /* 扰动频率 (rad/s)，= 0.05 */
    double escStep;              /* 积分步长，= 0.02 */
    double escHPFtau;            /* 高通时间常数 (s)，去除 J 直流分量，= 5.0 */
    double escLPFtau;            /* 低通时间常数 (s)，平滑梯度估计，= 10.0 */
    /* 性能指标权重 */
    double wU;                   /* 控制能耗，= 0.01 */
    double wDu;                  /* 控制变化率能耗，= 0.005 */
    /* 安全约束 */
    double maxUpdateFrac;        /* 单次更新幅值 ≤ 10% */
    double absMinUpdate;         /* P11：单次更新绝对下限（old=0 时比例上限为 0 会锁死更新），= 1e-3 */
    double zetaMin;              /* = 0.6 */
    double wnMax;                /* rad/s，= 0.5 */
    double oscMax;               /* 振荡幅值阈值 (deg)，= 5.0 */
    /* 高速去激活 */
    double highSpeedDeactivateKn;/* = 15.0 */
    /* 评估窗口 */
    double windowSec;            /* = 2π/0.05 ≈ 125.66 s（恰 1 个默认载波周期，见默认值处注释） */
    double dt;                   /* 控制周期 (s)：内部系数（HPF/ITAE/载波相位/窗口拍数）的时基，= 0.02 */
} auto_tuner_params_t;

/* P4：振荡检测器——基于航向误差的峰-峰幅值估计（跨完整周期） */
typedef struct {
    double max_pos_;
    double min_neg_;
    double last_pos_peak_;
    double last_neg_peak_;
    double amp_;
    int    prev_sign_;
} oscillation_detector_t;

typedef struct {
    auto_tuner_params_t p_;
    double   cur_kp_;            /* 当前增益（P11：基线建立后 ESC 拥有，不再跟随调度表） */
    double   cur_kd_;
    double   baseline_kp_;       /* 基线增益（回退目标） */
    double   baseline_kd_;
    double   base_k_;            /* P12：基线/重基线时的 K/T 估计（漂移判据基准） */
    double   base_t_;
    bool     baseline_established_;  /* 极点配置是否成功建立基线 */
    bool     enabled_;
    double   esc_phase_;         /* 载波相位 (rad) */
    double   grad_kp_;           /* LPF 后的梯度估计 */
    double   grad_kd_;
    double   last_j_;            /* 上窗代价 */
    /* P11：每拍因果解调状态（HPF 上一拍成本增量/输出、载波相关累积） */
    double   hpf_c_prev_;
    double   hpf_y_;
    double   demod_kp_sum_;
    double   demod_kd_sum_;
    uint32_t demod_count_;
    uint32_t win_counter_;       /* ESC 窗口节拍计数（原 escCounter_） */
    double window_elapsed_sec_, window_j_;
    uint64_t window_sample_count_;
    double last_window_sec_;
    uint64_t last_window_samples_;
    uint64_t settled_windows_, accepted_windows_, reverted_windows_;
    bool esc_active_, carrier_applied_;
    esc_freeze_reason_t freeze_reason_;
    double applied_phase_, applied_kp_, applied_kd_;
    /* P2 整改：固定容量环形数组（60 s / 0.02 s = 3000 点） */
    auto_tuner_ring_buffer_t window_err_;
    auto_tuner_ring_buffer_t window_delta_;
    auto_tuner_ring_buffer_t window_d_delta_;
    double   ref_age_sec_;       /* P12：参考未变累计时长 (s) */
    double   prev_ref_;          /* P12：航向参考变化检测（振荡检测门控） */
    double   prev_delta_;
    oscillation_detector_t osc_detector_;
} auto_tuner_t;

/* ==================== 环形缓冲（原 RingBuffer<double, WIN_N>） ==================== */

static inline void auto_tuner_ring_buffer_clear(auto_tuner_ring_buffer_t* self) {
    /* 原 C++ 成员声明 buf_[N] = {}（构造即清零，槽位始终有定义）；C 无 NSDMI，
     * 在 clear 归零复现该语义。行为等价：at() 只读 size_ 范围内的已写槽位。 */
    memset(self->buf_, 0, sizeof self->buf_);
    self->head_ = 0; self->size_ = 0;
}

static inline void auto_tuner_ring_buffer_push(auto_tuner_ring_buffer_t* self, double v) {
    self->buf_[self->head_] = v;
    self->head_ = (self->head_ + 1) % AUTO_TUNER_WIN_N;
    if (self->size_ < AUTO_TUNER_WIN_N) ++self->size_;
}

static inline size_t auto_tuner_ring_buffer_size(const auto_tuner_ring_buffer_t* self) {
    return self->size_;
}

/* 按写入顺序取值（最旧→最新，i=0 为最旧样本） */
static inline double auto_tuner_ring_buffer_at(const auto_tuner_ring_buffer_t* self, size_t i) {
    const size_t start = (self->size_ < AUTO_TUNER_WIN_N) ? 0 : self->head_;
    return self->buf_[(start + i) % AUTO_TUNER_WIN_N];
}

/* ==================== 振荡检测器（原 AutoTuner::OscillationDetector） ==================== */

/* P11 整改：同时清空历史峰，避免上一窗口的峰值泄漏进下一窗口 */
static inline void oscillation_detector_reset(oscillation_detector_t* self) {
    self->max_pos_ = 0.0; self->min_neg_ = 0.0;
    self->last_pos_peak_ = 0.0; self->last_neg_peak_ = 0.0;
    self->amp_ = 0.0; self->prev_sign_ = 0;
}

static inline void oscillation_detector_init(oscillation_detector_t* self) {
    oscillation_detector_reset(self);
}

static inline void oscillation_detector_update(oscillation_detector_t* self, double e, double dt) {
    const int sign = (e > 0) ? 1 : ((e < 0) ? -1 : 0);
    (void)dt;  /* 原接口保留 dt 形参（未使用） */
    if (sign != 0 && sign != self->prev_sign_ && self->prev_sign_ != 0) {
        /* 过零：结算 */
        if (self->prev_sign_ > 0) {
            /* 刚结束正半周期，保存正峰 */
            self->last_pos_peak_ = self->max_pos_;
            self->max_pos_ = e;  /* 重置 */
        } else {
            /* 刚结束负半周期，保存负峰并计算峰-峰 */
            self->last_neg_peak_ = self->min_neg_;
            self->min_neg_ = e;
            {
                const double pp = self->last_pos_peak_ - self->last_neg_peak_;
                if (pp > self->amp_) self->amp_ = pp;                 /* 取较大者（保守） */
                else                 self->amp_ = 0.9 * self->amp_ + 0.1 * pp;  /* 否则平滑衰减 */
            }
        }
    }
    if (sign >= 0 && e > self->max_pos_) self->max_pos_ = e;
    if (sign <= 0 && e < self->min_neg_) self->min_neg_ = e;
    if (sign != 0) self->prev_sign_ = sign;
}

static inline double oscillation_detector_amplitude(const oscillation_detector_t* self) {
    return self->amp_;
}

/* ==================== 参数与生命周期 ==================== */

/* 默认参数（对应原 C++ Params 的默认成员初始化值） */
static inline auto_tuner_params_t auto_tuner_default_params(void) {
    auto_tuner_params_t p;
    p.zeta = 0.85;
    p.wn   = 0.20;         /* rad/s */
    p.escAmp   = 0.05;     /* 扰动幅值（占增益比例） */
    p.escFreq  = 0.05;     /* 扰动频率 (rad/s) */
    p.escStep  = 0.02;     /* 积分步长 */
    p.escHPFtau = 5.0;     /* 高通时间常数 (s)，去除 J 直流分量 */
    p.escLPFtau = 10.0;    /* 低通时间常数 (s)，平滑梯度估计 */
    p.wU  = 0.01;          /* 控制能耗 */
    p.wDu = 0.005;         /* 控制变化率能耗 */
    p.maxUpdateFrac = 0.10;  /* 单次更新幅值 ≤ 10% */
    p.absMinUpdate  = 1e-3;  /* P11：单次更新绝对下限（old=0 时比例上限为 0 会锁死更新） */
    p.zetaMin  = 0.6;
    p.wnMax    = 0.5;        /* rad/s */
    p.oscMax   = 5.0;       /* 振荡幅值阈值 (deg) */
    p.highSpeedDeactivateKn = 15.0;
    /* 排查发现1整改：默认窗长 = 1 个默认载波周期（2π/escFreq ≈ 125.66 s）——
     * 解调 Σ hpf_y·sin/cos 只在整周期窗上正交；旧默认 60 s 仅 0.477 个周期，
     * 非整周期泄漏（ITAE 斜坡过 HPF 的稳态分量与载波相关）主导梯度，
     * 实测恒定误差开环下伪梯度每窗搬动 Kp ±2~3%。自定义 escFreq 时调用方
     * 应同步把 windowSec 取为载波周期整数倍。 */
    p.windowSec = 2.0 * AR_PI / p.escFreq;
    p.dt = 0.02;           /* 控制周期 (s)：内部系数（HPF/ITAE/载波相位/窗口拍数）的时基 */
    return p;
}

static inline void auto_tuner_reset(auto_tuner_t* self) {
    self->esc_phase_ = 0.0;
    auto_tuner_ring_buffer_clear(&self->window_err_);
    auto_tuner_ring_buffer_clear(&self->window_delta_);
    auto_tuner_ring_buffer_clear(&self->window_d_delta_);
    self->prev_delta_ = 0.0;
    self->baseline_kp_ = 0.0;
    self->baseline_kd_ = 0.0;
    self->last_j_ = 0.0;
    self->grad_kp_ = 0.0;
    self->grad_kd_ = 0.0;
    /* P11：每拍解调累积状态 */
    self->hpf_c_prev_ = 0.0;
    self->hpf_y_ = 0.0;
    self->demod_kp_sum_ = 0.0;
    self->demod_kd_sum_ = 0.0;
    self->demod_count_ = 0;
    self->enabled_ = false;
    oscillation_detector_reset(&self->osc_detector_);
    /* R1：随迁的编排状态 */
    self->baseline_established_ = false;
    self->cur_kp_ = 0.0;
    self->cur_kd_ = 0.0;
    self->base_k_ = 0.0;
    self->base_t_ = 0.0;
    self->win_counter_ = 0;
    self->prev_ref_ = 0.0;
    self->ref_age_sec_ = 0.0;
    self->window_elapsed_sec_ = self->window_j_ = 0.0;
    self->window_sample_count_ = 0;
    self->last_window_sec_ = 0.0;
    self->last_window_samples_ = 0;
    self->settled_windows_ = self->accepted_windows_ = self->reverted_windows_ = 0;
    self->esc_active_ = self->carrier_applied_ = false;
    self->freeze_reason_ = ESC_FROZEN_NO_BASELINE;
    self->applied_phase_ = self->applied_kp_ = self->applied_kd_ = 0.0;
}

/* 构造：默认参数（对应原默认构造函数） */
static inline void auto_tuner_init(auto_tuner_t* self) {
    self->p_ = auto_tuner_default_params();
    auto_tuner_reset(self);
}

/* 构造：指定参数（对应原 explicit AutoTuner(const Params&)） */
static inline void auto_tuner_init_params(auto_tuner_t* self, const auto_tuner_params_t* p) {
    self->p_ = *p;
    auto_tuner_reset(self);
}

/* 设置参数并复位（对应原 setParams 的复位语义） */
static inline void auto_tuner_set_params(auto_tuner_t* self, const auto_tuner_params_t* p) {
    self->p_ = *p;
    auto_tuner_reset(self);
}

static inline const auto_tuner_params_t* auto_tuner_params(const auto_tuner_t* self) {
    return &self->p_;
}

/* ==================== 只读查询 ==================== */

static inline bool auto_tuner_enabled(const auto_tuner_t* self) {
    return self->enabled_;
}

/* R1：基线状态可观测（替代仿真中"增益偏离 1e-9 反推"的迂回断言） */
static inline bool auto_tuner_baseline_established(const auto_tuner_t* self) {
    return self->baseline_established_;
}

/* R1：当前增益的只读投影（不含 ESC 载波）——测试与遥测观测增益所有权用
 * （原 currentGains(double&, double&) 出参版 → 按值返回 gain_command_t） */
static inline gain_command_t auto_tuner_current_gains(const auto_tuner_t* self) {
    gain_command_t g;
    g.Kp = self->cur_kp_;
    g.Kd = self->cur_kd_;
    g.valid = isfinite(g.Kp) && isfinite(g.Kd) && g.Kp > 0.0 && g.Kd >= 0.0;
    return g;
}

/* ==================== 极点配置与稳定门 ==================== */

/* 层2：极点配置重算（§3.10.4）
 * P6 整改：K/T 退化时返回 false；Kd clamp 到 ≥ 0
 * 公式全仓库唯一定义处（仿真场景安装调度表亦应调此处） */
static inline bool auto_tuner_pole_placement(double K, double T,
                                             double zeta, double wn,
                                             double* Kp, double* Kd) {
    double kdRaw;
    if (!isfinite(K) || !isfinite(T) || !isfinite(zeta) || !isfinite(wn)) return false;
    if (K < 1e-6 || T < 1e-6 || zeta <= 0.0 || wn <= 0.0) return false;
    *Kp = wn * wn * T / K;
    kdRaw = (2.0 * zeta * wn * T - 1.0) / K;
    *Kd = kdRaw < 0.0 ? 0.0 : kdRaw;  /* 负 Kd 会反向放大振荡，clamp */
    return isfinite(*Kp) && isfinite(*Kd);
}

/* §3.10.7 稳定性监控：四条件全满足才接受
 * P4 整改：osc_amp 由 oscillation_detector_t 实测，调用方可传
 * oscillation_detector_amplitude() 的读数。
 * 排查发现2整改：osc 是工况量而非候选增益的属性——tick 内部逐候选门与
 * 最终输出门在振荡超阈时以 0 传入（auto_tuner_gate_osc_），超阈处置
 * （回退基线 + 冻结 ESC）由 prepare_output_ 承担；直接调用方（基线建立、
 * 窗口结算裁决、调试 CLI check）仍应传实测读数。 */
static inline bool auto_tuner_stability_check(const auto_tuner_t* self,
                                              double K, double T,
                                              double Kp, double Kd,
                                              double osc_amp) {
    double wn, zeta;
    if (!isfinite(K) || !isfinite(T) || !isfinite(Kp) || !isfinite(Kd) ||
        !isfinite(osc_amp) || !isfinite(self->p_.wnMax) || !isfinite(self->p_.zetaMin) ||
        !isfinite(self->p_.oscMax)) return false;
    if (K < 1e-6 || T < 1e-6 || Kp <= 0.0 || Kd < 0.0 || osc_amp < 0.0) return false;
    wn = sqrt(Kp * K / T);
    zeta = (1.0 + Kd * K) / (2.0 * sqrt(T * Kp * K));
    if (!isfinite(wn) || !isfinite(zeta)) return false;
    if (zeta < self->p_.zetaMin) return false;
    if (wn > self->p_.wnMax) return false;
    if (osc_amp > self->p_.oscMax) return false;
    return true;
}

/* ==================== 内部机制（原 private；C 无私有性，导出供
 *                      tuner_debug_api.h 驱动，正常路径经 tick/establishBaseline 进入） ==================== */

/* 内部：计算 ITAE 性能指标 J = ∫(t|e| + wU|δ| + wDu|dδ|)dt */
static inline double auto_tuner_compute_j(const auto_tuner_t* self) {
    return self->window_j_;
}

/* 内部：设置基线增益（来自极点配置或人工标定） */
static inline void auto_tuner_set_baseline(auto_tuner_t* self, double Kp, double Kd) {
    self->baseline_kp_ = Kp;
    self->baseline_kd_ = Kd;
}

/* 内部：单次更新限幅
 * P11 整改：old==0 时比例上限为 0 会永久锁死更新（如极点配置把 Kd 钳到 0），
 *           取 max(|old|·frac, absMin) */
static inline double auto_tuner_clamp_update(const auto_tuner_t* self,
                                             double new_val, double old_val) {
    const double fracDelta = fabs(old_val) * self->p_.maxUpdateFrac;
    const double maxDelta  = fracDelta > self->p_.absMinUpdate ? fracDelta : self->p_.absMinUpdate;
    double d = new_val - old_val;
    if (d >  maxDelta) d =  maxDelta;
    if (d < -maxDelta) d = -maxDelta;
    return old_val + d;
}

/* 内部：回退——恢复基线 */
static inline void auto_tuner_revert(const auto_tuner_t* self, double* Kp, double* Kd) {
    *Kp = self->baseline_kp_;
    *Kd = self->baseline_kd_;
}

/* 独立窗口统计是真实窗口来源；环形数组仅供诊断查看最近样本。 */
static inline void auto_tuner_clear_window_(auto_tuner_t* self) {
    self->window_elapsed_sec_ = self->window_j_ = 0.0;
    self->window_sample_count_ = 0;
    self->win_counter_ = 0;
    self->hpf_c_prev_ = self->hpf_y_ = 0.0;
    self->demod_kp_sum_ = self->demod_kd_sum_ = 0.0;
    self->demod_count_ = 0;
    auto_tuner_ring_buffer_clear(&self->window_err_);
    auto_tuner_ring_buffer_clear(&self->window_delta_);
    auto_tuner_ring_buffer_clear(&self->window_d_delta_);
}

/* 初次/重新建立基线以及阶段切换均丢弃旧梯度和载波因果关系。 */
static inline void auto_tuner_rebase_esc(auto_tuner_t* self) {
    auto_tuner_clear_window_(self);
    self->grad_kp_ = self->grad_kd_ = 0.0;
    self->prev_delta_ = 0.0;
    self->carrier_applied_ = false;
}

/* 同一成本定义、真实 dt；phase 必须来自已经施加的上一控制区间。 */
static inline void auto_tuner_accumulate_dt_(auto_tuner_t* self, double e, double delta,
                                              bool osc_eligible, double dt,
                                              bool demodulate, double phase) {
    const double ddelta = delta - self->prev_delta_;
    const double c = (self->window_elapsed_sec_ * fabs(e) + self->p_.wU * fabs(delta)
                    + self->p_.wDu * fabs(ddelta)) * dt;
    double alphaH;
    if (!isfinite(e) || !isfinite(delta) || !isfinite(dt) || dt <= 0.0 ||
        !isfinite(c) || !isfinite(self->window_j_ + c) ||
        !isfinite(self->window_elapsed_sec_ + dt)) return;
    auto_tuner_ring_buffer_push(&self->window_err_, fabs(e));
    auto_tuner_ring_buffer_push(&self->window_delta_, fabs(delta));
    auto_tuner_ring_buffer_push(&self->window_d_delta_, fabs(ddelta));
    self->prev_delta_ = delta;
    self->window_j_ += c;
    self->window_elapsed_sec_ += dt;
    ++self->window_sample_count_;
    if (self->win_counter_ < UINT32_MAX) ++self->win_counter_;
    if (osc_eligible) oscillation_detector_update(&self->osc_detector_, e, dt);
    if (!demodulate) return;
    alphaH = self->p_.escHPFtau / (self->p_.escHPFtau + dt);
    self->hpf_y_ = alphaH * (self->hpf_y_ + c - self->hpf_c_prev_);
    self->hpf_c_prev_ = c;
    self->demod_kp_sum_ += self->hpf_y_ * sin(phase);
    self->demod_kd_sum_ += self->hpf_y_ * cos(phase);
    if (self->demod_count_ < UINT32_MAX) ++self->demod_count_;
}

/* 调试兼容原语：可单独激励，使用名义周期及显式当前相位。
 * 正常 tick 通过上面的共享实现传真实 dt 与实际已施加载波相位。 */
static inline void auto_tuner_accumulate(auto_tuner_t* self, double e, double delta,
                                         bool osc_eligible) {
    auto_tuner_accumulate_dt_(self, e, delta, osc_eligible, self->p_.dt,
                              self->enabled_, self->esc_phase_);
}

static inline void auto_tuner_esc_dither_dt_(auto_tuner_t* self, double* Kp, double* Kd,
                                             double dt) {
    if (!self->enabled_) return;
    self->applied_phase_ = self->esc_phase_;
    *Kp *= 1.0 + self->p_.escAmp * sin(self->applied_phase_);
    *Kd *= 1.0 + self->p_.escAmp * cos(self->applied_phase_);
    self->applied_kp_ = *Kp; self->applied_kd_ = *Kd;
    self->carrier_applied_ = true;
    self->esc_phase_ = fmod(self->esc_phase_ + self->p_.escFreq * dt, 2.0 * AR_PI);
}

static inline void auto_tuner_esc_dither(auto_tuner_t* self, double* Kp, double* Kd) {
    auto_tuner_esc_dither_dt_(self, Kp, Kd, self->p_.dt);
}

/* 正常路径仅结算完整有效窗；调试原语允许显式结算当前的部分窗口。 */
static inline void auto_tuner_esc_step(auto_tuner_t* self, double* Kp, double* Kd) {
    double gKp = 0.0, gKd = 0.0, alphaL, newKp, newKd;
    const double duration = self->window_elapsed_sec_ > 0.0
                          ? self->window_elapsed_sec_ : self->p_.windowSec;
    if (!self->enabled_) return;
    self->last_j_ = auto_tuner_compute_j(self);
    self->last_window_sec_ = self->window_elapsed_sec_;
    self->last_window_samples_ = self->window_sample_count_;
    if (self->demod_count_ > 0 && self->p_.escAmp > 0.0) {
        /* 固定 dt 时等于旧的 2/(a*N)；变周期时以真实窗口时长归一化。 */
        const double norm = 2.0 * self->p_.dt / (self->p_.escAmp * duration);
        gKp = self->demod_kp_sum_ * norm;
        gKd = self->demod_kd_sum_ * norm;
    }
    alphaL = duration / (self->p_.escLPFtau + duration);
    self->grad_kp_ = (1.0 - alphaL) * self->grad_kp_ + alphaL * gKp;
    self->grad_kd_ = (1.0 - alphaL) * self->grad_kd_ + alphaL * gKd;
    newKp = auto_tuner_clamp_update(self, *Kp - self->p_.escStep * self->grad_kp_, *Kp);
    newKd = auto_tuner_clamp_update(self, *Kd - self->p_.escStep * self->grad_kd_, *Kd);
    *Kp = newKp > 0.0 ? newKp : 0.0;
    *Kd = newKd > 0.0 ? newKd : 0.0;
    auto_tuner_clear_window_(self);
}

/* 矩形包络保守覆盖整个 sin/cos 周期，不能只检查中心后任意加扰动。 */
static inline bool auto_tuner_envelope_check(const auto_tuner_t* self,
                                              double K, double T, double Kp, double Kd,
                                              double osc_amp) {
    const double a = self->p_.escAmp;
    return isfinite(a) && a >= 0.0 && a < 1.0 &&
        auto_tuner_stability_check(self, K, T, Kp, Kd, osc_amp) &&
        auto_tuner_stability_check(self, K, T, Kp * (1.0 + a), Kd * (1.0 - a), osc_amp);
}

/* 内部：R1 评估并应用辨识估计——tick 周期路径与 establish_baseline 一次性路径的共享实现
 * drift_gate=true 时执行 P12 漂移检查（漂移在阈值内交给 ESC 连续调参，不动基线）
 * 初次与后续基线都必须重锚；force_rebase 形参保留源接口兼容 */
static inline bool auto_tuner_apply_estimate(auto_tuner_t* self, double K, double T,
                                             double osc_amp, bool drift_gate, bool force_rebase) {
    double Kp2, Kd2;
    (void)force_rebase;  /* 初次与后续基线现在都必须重锚。 */
    if (drift_gate && self->baseline_established_) {
        const double absBaseK = fabs(self->base_k_);
        const double absBaseT = fabs(self->base_t_);
        const double kDenom = absBaseK > AUTO_TUNER_REBASELINE_K_FLOOR
                            ? absBaseK : AUTO_TUNER_REBASELINE_K_FLOOR;
        const double tDenom = absBaseT > AUTO_TUNER_REBASELINE_T_FLOOR
                            ? absBaseT : AUTO_TUNER_REBASELINE_T_FLOOR;
        if (fabs(K - self->base_k_) <= AUTO_TUNER_REBASELINE_TOL * kDenom
            && fabs(T - self->base_t_) <= AUTO_TUNER_REBASELINE_TOL * tDenom) {
            return false;  /* P12：漂移在阈值内，ESC 自治 */
        }
    }
    if (!auto_tuner_pole_placement(K, T, self->p_.zeta, self->p_.wn, &Kp2, &Kd2))
        return false;  /* P6 */
    if (!auto_tuner_stability_check(self, K, T, Kp2, Kd2, osc_amp))
        return false;  /* P4/§3.10.7 */
    auto_tuner_set_baseline(self, Kp2, Kd2);
    self->baseline_established_ = true;
    self->cur_kp_ = Kp2; self->cur_kd_ = Kd2;
    self->base_k_ = K; self->base_t_ = T;  /* P12：记录本次基线对应的 K/T 估计（漂移判据基准） */
    auto_tuner_rebase_esc(self);
    return true;
}

/* 内部：ESC 窗口结算（原 autopilot_core 的 escTrigger，R1 内收）：
 * 仅在启用且基线已建立时执行；稳定性检查不通过则回退基线 */
static inline void auto_tuner_settle_window(auto_tuner_t* self, const id_snapshot_t* id) {
    double Kp, Kd;
    if (!self->enabled_ || !self->baseline_established_ || self->window_sample_count_ == 0) return;
    Kp = self->cur_kp_; Kd = self->cur_kd_;
    auto_tuner_esc_step(self, &Kp, &Kd);
    ++self->settled_windows_;
    if (id->valid && auto_tuner_envelope_check(self, id->K, id->T, Kp, Kd,
                                              oscillation_detector_amplitude(&self->osc_detector_))) {
        self->cur_kp_ = Kp; self->cur_kd_ = Kd;
        ++self->accepted_windows_;
        return;
    }
    ++self->reverted_windows_;
    auto_tuner_revert(self, &self->cur_kp_, &self->cur_kd_);
    auto_tuner_rebase_esc(self);
    /* 回退基线只是候选值；最终输出仍须按本拍模型检查，不能假定旧基线安全。 */
}

static inline void auto_tuner_freeze_(auto_tuner_t* self, esc_freeze_reason_t reason) {
    if (self->esc_active_ || self->carrier_applied_ || self->window_sample_count_ > 0 ||
        self->grad_kp_ != 0.0 || self->grad_kd_ != 0.0) auto_tuner_rebase_esc(self);
    self->esc_active_ = false;
    self->freeze_reason_ = reason;
}

/* 暂停保留模型/中心/累计结算统计，清除整个测量阶段。 */
static inline void auto_tuner_suspend(auto_tuner_t* self) {
    self->enabled_ = false;
    auto_tuner_rebase_esc(self);
    self->esc_active_ = false;
    self->freeze_reason_ = ESC_FROZEN_SUSPENDED;
    oscillation_detector_reset(&self->osc_detector_);
    self->ref_age_sec_ = 0.0;
    self->prev_ref_ = NAN;
}

/* 故障恢复挂起（autopilot_core 拒帧恢复路径专用）：与 auto_tuner_suspend 一样
 * 丢弃跨故障间隔的窗口/解调/载波因果，但保留振荡检测器与参考稳定计时——
 * 单拍拒帧不使已测振荡证据失效；若一并清零，稳定门会进入 ≥30 s 盲期，
 * 振荡跳闸→清零→自愈循环（排查发现2整改）。模式切换/机动抢占开始新测量
 * 阶段，仍用 auto_tuner_suspend 全清。 */
static inline void auto_tuner_suspend_recovery(auto_tuner_t* self) {
    self->enabled_ = false;
    auto_tuner_rebase_esc(self);
    self->esc_active_ = false;
    self->freeze_reason_ = ESC_FROZEN_SUSPENDED;
    /* 振荡检测器、ref_age_sec_、prev_ref_ 保留 */
}

/* 排查发现2整改：振荡幅值是工况量而非候选增益的属性——同一 osc 对 center/baseline/sched
 * 三个候选同值否决会让"振荡→回退基线"分支数学不可达（输出只能转 invalid）。
 * 现改为：osc 超阈时 prepare_output_ 走确定性回退（基线优先、调度值兜底）并冻结
 * ESC（ESC_FROZEN_OSCILLATION）；逐候选代数门与最终输出门一律改用 gate_osc
 * （超阈时按 0 传入，osc 条件已在上游回退路径处置）。 */
static inline bool auto_tuner_osc_unsafe_(const auto_tuner_t* self) {
    const double osc = oscillation_detector_amplitude(&self->osc_detector_);
    return isfinite(osc) && isfinite(self->p_.oscMax) && osc > self->p_.oscMax;
}

static inline double auto_tuner_gate_osc_(const auto_tuner_t* self) {
    return auto_tuner_osc_unsafe_(self) ? 0.0
                                        : oscillation_detector_amplitude(&self->osc_detector_);
}

/* 验证中心并决定整个载波周期是否可以工作；未知模型明确冻结 ESC。
 * 振荡超阈且模型已知时中心（可能由 ESC 扰动推出）不再可信，让位于基线回退路径。 */
static inline bool auto_tuner_prepare_output_(auto_tuner_t* self, const tuner_input_t* in) {
    /* 标定调度表与显式停用模式不归 ESC 接管，瞬态辨识不能否决其增益。
     * 已启用且已建立自主基线后，最新有效模型才是最终稳定门的适用模型。 */
    const bool known = self->enabled_ && self->baseline_established_ &&
                       in->id.valid && isfinite(in->id.K) && isfinite(in->id.T) &&
                       in->id.K > 0.0 && in->id.T > 0.0;
    const bool osc_unsafe = auto_tuner_osc_unsafe_(self);
    const double gate_osc = auto_tuner_gate_osc_(self);
    bool finite_center = isfinite(self->cur_kp_) && isfinite(self->cur_kd_) &&
                         self->cur_kp_ > 0.0 && self->cur_kd_ >= 0.0;
    if (!finite_center || (osc_unsafe && known) ||
        (known && !auto_tuner_stability_check(self, in->id.K, in->id.T,
                                              self->cur_kp_, self->cur_kd_, gate_osc))) {
        if (known && self->baseline_established_ &&
            auto_tuner_stability_check(self, in->id.K, in->id.T,
                                       self->baseline_kp_, self->baseline_kd_, gate_osc)) {
            self->cur_kp_ = self->baseline_kp_; self->cur_kd_ = self->baseline_kd_;
        } else if (known && auto_tuner_stability_check(self, in->id.K, in->id.T,
                                                      in->schedKp, in->schedKd, gate_osc)) {
            self->cur_kp_ = in->schedKp; self->cur_kd_ = in->schedKd;
        } else {
            auto_tuner_freeze_(self, ESC_FROZEN_UNSAFE_CENTER);
            return false;
        }
        auto_tuner_rebase_esc(self);
    }
    if (!self->enabled_) auto_tuner_freeze_(self, ESC_FROZEN_HIGH_SPEED);
    else if (!self->baseline_established_) auto_tuner_freeze_(self, ESC_FROZEN_NO_BASELINE);
    else if (!known) auto_tuner_freeze_(self, ESC_FROZEN_NO_MODEL);
    else if (self->p_.escAmp == 0.0 || self->p_.escFreq == 0.0)
        auto_tuner_freeze_(self, ESC_FROZEN_DISABLED);
    else if (osc_unsafe) auto_tuner_freeze_(self, ESC_FROZEN_OSCILLATION);
    else if (!auto_tuner_envelope_check(self, in->id.K, in->id.T,
                                        self->cur_kp_, self->cur_kd_, gate_osc))
        auto_tuner_freeze_(self, ESC_FROZEN_ENVELOPE);
    else {
        self->esc_active_ = true;
        self->freeze_reason_ = ESC_FREEZE_NONE;
    }
    return true;
}

/* 测量上一控制区间 → 因果解调 → 真实时间完整窗结算 → 产生下一拍载波。 */
static inline gain_command_t auto_tuner_tick(auto_tuner_t* self, const tuner_input_t* in) {
    gain_command_t cmd = auto_tuner_current_gains(self);
    double e;
    const bool was_enabled = self->enabled_;
    /* 每拍校验覆盖 tick 实际消费的全部输入与参数字段（排查发现3整改：旧清单
     * 遗漏半数参数字段——NaN absMinUpdate 静默解除 10% 安全钳制、负 escStep
     * 变梯度上升、NaN wU 使成本非有限隔拍拒帧、escHPFtau=0 让 HPF 恒零停摆、
     * wn>wnMax 使基线永远建不起来，均无报错；现一律首拍 INVALID_INPUT 拒绝）。 */
    if (!in || !isfinite(in->headingRefDeg) || !isfinite(in->headingDeg) ||
        !isfinite(in->rudderDeg) || !isfinite(in->speedKn) || !isfinite(in->dt) || in->dt <= 0.0 ||
        !isfinite(self->p_.windowSec) || self->p_.windowSec <= 0.0 ||
        !isfinite(self->p_.dt) || self->p_.dt <= 0.0 ||
        !isfinite(self->p_.escAmp) || self->p_.escAmp < 0.0 || self->p_.escAmp >= 1.0 ||
        !isfinite(self->p_.escFreq) || self->p_.escFreq < 0.0 ||
        !isfinite(self->p_.escFreq * in->dt) ||
        !isfinite(self->p_.escHPFtau) || self->p_.escHPFtau <= 0.0 ||
        !isfinite(self->p_.escLPFtau) || self->p_.escLPFtau < 0.0 ||
        !isfinite(self->p_.escStep) || self->p_.escStep <= 0.0 ||
        !isfinite(self->p_.maxUpdateFrac) || self->p_.maxUpdateFrac < 0.0 ||
        !isfinite(self->p_.absMinUpdate) || self->p_.absMinUpdate < 0.0 ||
        !isfinite(self->p_.wU) || self->p_.wU < 0.0 ||
        !isfinite(self->p_.wDu) || self->p_.wDu < 0.0 ||
        !isfinite(self->p_.zeta) || self->p_.zeta <= 0.0 ||
        !isfinite(self->p_.wn) || self->p_.wn <= 0.0 ||
        !isfinite(self->p_.zetaMin) || self->p_.zetaMin <= 0.0 ||
        !isfinite(self->p_.wnMax) || self->p_.wnMax <= 0.0 ||
        self->p_.wn > self->p_.wnMax ||
        !isfinite(self->p_.oscMax) || self->p_.oscMax <= 0.0 ||
        !isfinite(self->p_.highSpeedDeactivateKn)) {
        auto_tuner_freeze_(self, ESC_FROZEN_INVALID_INPUT);
        cmd.valid = false;
        return cmd;
    }
    self->enabled_ = in->speedKn <= self->p_.highSpeedDeactivateKn;
    if (was_enabled && !self->enabled_) {
        auto_tuner_suspend(self);
        self->freeze_reason_ = ESC_FROZEN_HIGH_SPEED;
    }
    if (!self->baseline_established_) {
        self->cur_kp_ = in->schedKp; self->cur_kd_ = in->schedKd;
    }
    e = ar_angle_diff_deg(in->headingRefDeg, in->headingDeg);
    if (self->enabled_) {
        if (in->headingRefDeg != self->prev_ref_) {
            self->prev_ref_ = in->headingRefDeg;
            self->ref_age_sec_ = 0.0;
            oscillation_detector_reset(&self->osc_detector_);
        } else self->ref_age_sec_ += in->dt;
        if (self->ref_age_sec_ >= AUTO_TUNER_OSC_REF_SETTLE_SEC)
            oscillation_detector_update(&self->osc_detector_, e, in->dt);
        if (in->id.excited && in->id.valid)
            auto_tuner_apply_estimate(self, in->id.K, in->id.T,
                                      oscillation_detector_amplitude(&self->osc_detector_), true, false);
    }
    if (!auto_tuner_prepare_output_(self, in)) {
        cmd = auto_tuner_current_gains(self);
        cmd.valid = false;
        return cmd;
    }
    /* 初次载波之前的样本、暂停期间样本不具有本窗因果关系。 */
    if (self->esc_active_ && self->carrier_applied_) {
        const uint64_t before = self->window_sample_count_;
        auto_tuner_accumulate_dt_(self, e, in->rudderDeg, false, in->dt, true, self->applied_phase_);
        if (self->window_sample_count_ == before) {
            auto_tuner_freeze_(self, ESC_FROZEN_INVALID_INPUT);
            cmd.valid = false;
            return cmd;
        }
        /* 仅容忍累计浮点误差；不整除窗口以跨界拍的实际时长结算。 */
        if (self->window_elapsed_sec_ + 1e-10 * self->p_.windowSec >= self->p_.windowSec)
            auto_tuner_settle_window(self, &in->id);
    } else self->prev_delta_ = in->rudderDeg;
    cmd = auto_tuner_current_gains(self);
    if (!auto_tuner_prepare_output_(self, in)) {
        cmd.valid = false;
        return cmd;
    }
    cmd = auto_tuner_current_gains(self);
    if (self->esc_active_) auto_tuner_esc_dither_dt_(self, &cmd.Kp, &cmd.Kd, in->dt);
    cmd.valid = isfinite(cmd.Kp) && isfinite(cmd.Kd) && cmd.Kp > 0.0 && cmd.Kd >= 0.0;
    /* 最终输出门与逐候选门一致使用 gate_osc：振荡超阈已由 prepare_output_
     * 回退基线/调度值并冻结 ESC（无载波叠加），此处只做代数条件复核。 */
    if (self->enabled_ && self->baseline_established_ && in->id.valid)
        cmd.valid = cmd.valid && auto_tuner_stability_check(self, in->id.K, in->id.T,
                          cmd.Kp, cmd.Kd, auto_tuner_gate_osc_(self));
    if (!cmd.valid) auto_tuner_freeze_(self, ESC_FROZEN_UNSAFE_CENTER);
    return cmd;
}

/* 一次性评估并建立基线（P14 辨识试验收官；亦可供人工标定注入）。
 * 与 auto_tuner_tick() 的周期评估共享同一内部路径；语义差异：
 *   不做漂移检查（试验的明确产出）；振荡测量在机动刚结束时无效，osc 以 0 传入，
 *   由 ζ/ωn 代数条件把关；恒重锚 ESC。
 * 返回：基线是否建立（映射试验 OK/FAILED） */
static inline bool auto_tuner_establish_baseline(auto_tuner_t* self, const id_snapshot_t* snap) {
    if (!snap->excited || !snap->valid) return false;
    return auto_tuner_apply_estimate(self, snap->K, snap->T, 0.0,
                                     false /*driftGate*/, true /*forceRebase*/);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* AUTO_TUNER_H */
