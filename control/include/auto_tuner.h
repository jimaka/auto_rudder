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

/* 环形缓冲容量：60 s / 0.02 s = 3000 点（原 RingBuffer<double, WIN_N> 的编译期容量） */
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
} gain_command_t;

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
    double windowSec;            /* = 60.0 */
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
    p.windowSec = 60.0;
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
    if (!isfinite(K) || !isfinite(T)) return false;
    if (fabs(K) < 1e-6 || fabs(T) < 1e-6) return false;
    *Kp = wn * wn * T / K;
    kdRaw = (2.0 * zeta * wn * T - 1.0) / K;
    *Kd = kdRaw < 0.0 ? 0.0 : kdRaw;  /* 负 Kd 会反向放大振荡，clamp */
    return true;
}

/* §3.10.7 稳定性监控：四条件全满足才接受
 * P4 整改：osc_amp 由 oscillation_detector_t 实测，调用方可传
 * oscillation_detector_amplitude() 的读数 */
static inline bool auto_tuner_stability_check(const auto_tuner_t* self,
                                              double K, double T,
                                              double Kp, double Kd,
                                              double osc_amp) {
    double wn, zeta;
    if (!isfinite(K) || !isfinite(T)) return false;
    if (fabs(K) < 1e-6 || fabs(T) < 1e-6) return false;
    if (Kp <= 0.0) return false;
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
    double J = 0.0;
    double t = 0.0;
    size_t i, n;
    n = auto_tuner_ring_buffer_size(&self->window_err_);
    if (n == 0) return 0.0;
    for (i = 0; i < n; ++i, t += self->p_.dt) {
        J += (t * auto_tuner_ring_buffer_at(&self->window_err_, i)
            + self->p_.wU  * auto_tuner_ring_buffer_at(&self->window_delta_, i)
            + self->p_.wDu * auto_tuner_ring_buffer_at(&self->window_d_delta_, i)) * self->p_.dt;
    }
    return J;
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

/* 内部：P12 整改——显式重基线（K/T 估计漂移超阈值）时触发：ESC 积分/解调/
 *   窗口样本清零重锚。旧梯度与旧窗口成本是围绕旧增益、旧模型测得的，重锚后
 *   继续积分会把陈旧梯度施加到新基线上。载波相位 esc_phase_ 不清：相位连续
 *   可避免重锚拍载波突跳。 */
static inline void auto_tuner_rebase_esc(auto_tuner_t* self) {
    self->grad_kp_ = 0.0;
    self->grad_kd_ = 0.0;
    self->hpf_c_prev_ = 0.0;
    self->hpf_y_ = 0.0;
    self->demod_kp_sum_ = 0.0;
    self->demod_kd_sum_ = 0.0;
    self->demod_count_ = 0;
    auto_tuner_ring_buffer_clear(&self->window_err_);
    auto_tuner_ring_buffer_clear(&self->window_delta_);
    auto_tuner_ring_buffer_clear(&self->window_d_delta_);
    self->prev_delta_ = 0.0;
}

/* 内部：累积性能指标样本（每控制周期由 auto_tuner_tick() 调用）
 * 输入：航向误差 e (deg)、舵角 δ (deg)
 * P11 整改：启用 ESC 时同步做因果解调累积——每拍计算成本增量 c_k，
 *           经按控制周期 dt 设计的一阶 HPF 去直流后乘以当前扰动载波 sin/cos，
 *           窗末由 auto_tuner_esc_step() 归一化为梯度估计
 * P12 整改：osc_eligible=false 时跳过振荡检测喂入（参考机动期间误差摆动是
 *           指令响应而非闭环振荡）；成本累积与 ESC 解调不受影响。 */
static inline void auto_tuner_accumulate(auto_tuner_t* self, double e, double delta,
                                         bool osc_eligible) {
    const double ddelta = delta - self->prev_delta_;
    /* 本拍在窗口内的时刻（ITAE 时间权重） */
    const double t = (double)auto_tuner_ring_buffer_size(&self->window_err_) * self->p_.dt;
    double c, alphaH;
    auto_tuner_ring_buffer_push(&self->window_err_, fabs(e));
    auto_tuner_ring_buffer_push(&self->window_delta_, fabs(delta));
    auto_tuner_ring_buffer_push(&self->window_d_delta_, fabs(ddelta));
    self->prev_delta_ = delta;
    /* P4：振荡检测器同步累积原始误差（带符号） */
    if (osc_eligible) oscillation_detector_update(&self->osc_detector_, e, self->p_.dt);

    if (!self->enabled_) return;
    /* 本拍成本增量（与 auto_tuner_compute_j 的被积函数一致） */
    c = (t * fabs(e) + self->p_.wU * fabs(delta)
       + self->p_.wDu * fabs(ddelta)) * self->p_.dt;
    /* 一阶高通（后向欧拉离散，α 按真实采样周期 dt 计算）去除直流/慢漂 */
    alphaH = self->p_.escHPFtau / (self->p_.escHPFtau + self->p_.dt);
    self->hpf_y_ = alphaH * (self->hpf_y_ + c - self->hpf_c_prev_);
    self->hpf_c_prev_ = c;
    /* 因果解调：与 auto_tuner_esc_dither() 本拍施加的载波同相相关 */
    self->demod_kp_sum_ += self->hpf_y_ * sin(self->esc_phase_);
    self->demod_kd_sum_ += self->hpf_y_ * cos(self->esc_phase_);
    ++self->demod_count_;
}

/* 内部：层3 ESC 扰动注入（每控制周期一次）—— P11 整改新增
 *   经典摄动 ESC 要求在测量窗口内把 a·sin(ωt) 叠加到被调参数上，
 *   否则增益恒定，窗末"梯度"没有因果来源。
 *   Kp 用 sin 载波、Kd 用 cos 载波（正交，便于双参数同时解调）。 */
static inline void auto_tuner_esc_dither(auto_tuner_t* self, double* Kp, double* Kd) {
    if (!self->enabled_) return;
    *Kp *= 1.0 + self->p_.escAmp * sin(self->esc_phase_);
    *Kd *= 1.0 + self->p_.escAmp * cos(self->esc_phase_);
    self->esc_phase_ += self->p_.escFreq * self->p_.dt;  /* 载波相位按控制周期推进 */
    if (self->esc_phase_ > 2.0 * AR_PI) self->esc_phase_ -= 2.0 * AR_PI;
}

/* 内部：层3 ESC 窗口结算（每评估窗口一次）
 *   每拍解调累积量 → 归一化梯度 → LPF（按窗口周期取系数）→ 积分器 + 幅值约束
 *   P2 整改：用标准 ESC 替代朴素 dJ·sin 相关
 *   P11 整改：梯度改为来自 auto_tuner_accumulate() 的每拍因果解调；旧实现把按 dt 设计的
 *            HPF/LPF 用在每 windowSec 才来一个的样本上，梯度被衰减 2~3 个量级 */
static inline void auto_tuner_esc_step(auto_tuner_t* self, double* Kp, double* Kd) {
    double gKp = 0.0, gKd = 0.0;
    double alphaL, newKp, newKd;
    if (!self->enabled_) return;

    self->last_j_ = auto_tuner_compute_j(self);
    /* 解调累积量归一化：ĝ = 2·Σ(y·载波)/(a·N) ≈ ∂J/∂(增益相对摄动) */
    if (self->demod_count_ > 0 && self->p_.escAmp > 0.0) {
        const double norm = 2.0 / (self->p_.escAmp * (double)self->demod_count_);
        gKp = self->demod_kp_sum_ * norm;
        gKd = self->demod_kd_sum_ * norm;
    }
    /* LPF 平滑梯度估计：输入每 windowSec 到达一次，系数按 windowSec 计算 */
    alphaL = self->p_.windowSec / (self->p_.escLPFtau + self->p_.windowSec);
    self->grad_kp_ = (1.0 - alphaL) * self->grad_kp_ + alphaL * gKp;
    self->grad_kd_ = (1.0 - alphaL) * self->grad_kd_ + alphaL * gKd;
    /* 梯度下降（积分器）+ 更新幅值约束；增益不为负 */
    newKp = *Kp - self->p_.escStep * self->grad_kp_;
    newKd = *Kd - self->p_.escStep * self->grad_kd_;
    newKp = auto_tuner_clamp_update(self, newKp, *Kp);
    newKd = auto_tuner_clamp_update(self, newKd, *Kd);
    *Kp = newKp > 0.0 ? newKp : 0.0;
    *Kd = newKd > 0.0 ? newKd : 0.0;
    /* 窗口结算：清空本窗样本与解调累积，下一窗从零开始（非重叠窗） */
    auto_tuner_ring_buffer_clear(&self->window_err_);
    auto_tuner_ring_buffer_clear(&self->window_delta_);
    auto_tuner_ring_buffer_clear(&self->window_d_delta_);
    self->hpf_c_prev_ = 0.0;
    self->hpf_y_ = 0.0;
    self->demod_kp_sum_ = 0.0;
    self->demod_kd_sum_ = 0.0;
    self->demod_count_ = 0;
}

/* 内部：R1 评估并应用辨识估计——tick 周期路径与 establish_baseline 一次性路径的共享实现
 * drift_gate=true 时执行 P12 漂移检查（漂移在阈值内交给 ESC 连续调参，不动基线）
 * force_rebase=true 时恒重锚；否则仅在"重基线"（已有旧基线）时重锚 */
static inline bool auto_tuner_apply_estimate(auto_tuner_t* self, double K, double T,
                                             double osc_amp, bool drift_gate, bool force_rebase) {
    double Kp2, Kd2;
    bool rebaseline;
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
    rebaseline = self->baseline_established_;
    auto_tuner_set_baseline(self, Kp2, Kd2);
    self->baseline_established_ = true;
    self->cur_kp_ = Kp2; self->cur_kd_ = Kd2;
    self->base_k_ = K; self->base_t_ = T;  /* P12：记录本次基线对应的 K/T 估计（漂移判据基准） */
    if (force_rebase || rebaseline) {
        /* P12：显式重基线——ESC 积分器清零重锚（旧梯度围绕旧增益旧模型测得，
         *      不得施加到新基线），窗口节拍重对齐 */
        auto_tuner_rebase_esc(self);
        self->win_counter_ = 0;
    }
    return true;
}

/* 内部：ESC 窗口结算（原 autopilot_core 的 escTrigger，R1 内收）：
 * 仅在启用且基线已建立时执行；稳定性检查不通过则回退基线 */
static inline void auto_tuner_settle_window(auto_tuner_t* self, const id_snapshot_t* id) {
    double Kp, Kd, Khat, That;
    if (!self->enabled_ || !self->baseline_established_) return;
    Kp = self->cur_kp_; Kd = self->cur_kd_;
    auto_tuner_esc_step(self, &Kp, &Kd);
    Khat = id->valid ? id->K : 0.0;
    That = id->valid ? id->T : 0.0;
    if (Khat > 0.0 && That > 0.0 &&
        auto_tuner_stability_check(self, Khat, That, Kp, Kd,
                                   oscillation_detector_amplitude(&self->osc_detector_))) {
        self->cur_kp_ = Kp; self->cur_kd_ = Kd;  /* 接受 ESC 更新（P11：持久化） */
        return;
    }
    auto_tuner_revert(self, &self->cur_kp_, &self->cur_kd_);  /* 回退基线 */
}

/* ==================== 对外动作接口（R1 深化后仅 3 个） ==================== */

/* 每拍：给出本拍应施加的增益。内部依次完成：
 *   速度门控 → 基线未建立时跟随调度值 → 辨识评估（漂移检查+极点配置+稳定门）
 *   → 性能样本累积（含振荡检测门控与 ESC 因果解调）→ ESC 窗口结算（稳定门+回退）
 *   → ESC 扰动注入 → 返回增益 */
static inline gain_command_t auto_tuner_tick(auto_tuner_t* self, const tuner_input_t* in) {
    double e, Kp, Kd;
    uint32_t winBeats;
    gain_command_t cmd;

    /* 速度门控（§3.10.6，R1 内收：门控阈值是 Params，判定不再依赖调用方） */
    self->enabled_ = (in->speedKn <= self->p_.highSpeedDeactivateKn);

    /* 基线未建立：当前增益跟随调度名义值（P11：否则 ESC 增益每拍被调度表覆盖） */
    if (!self->baseline_established_) { self->cur_kp_ = in->schedKp; self->cur_kd_ = in->schedKd; }

    /* 周期辨识评估（P6：仅物理合理才配置；P12：漂移超阈值才显式重基线） */
    if (self->enabled_ && in->id.excited && in->id.valid) {
        auto_tuner_apply_estimate(self, in->id.K, in->id.T,
                                  oscillation_detector_amplitude(&self->osc_detector_),
                                  true /*driftGate*/, false /*forceRebase*/);
    }

    /* P12 振荡检测门控（R1 随迁）：参考稳定满 AUTO_TUNER_OSC_REF_SETTLE_SEC 才喂入——
     * 参考机动期间误差摆动是指令响应而非闭环振荡 */
    if (in->headingRefDeg != self->prev_ref_) { self->prev_ref_ = in->headingRefDeg; self->ref_age_sec_ = 0.0; }
    else                                      { self->ref_age_sec_ += in->dt; }
    e = ar_angle_diff_deg(in->headingRefDeg, in->headingDeg);
    auto_tuner_accumulate(self, e, in->rudderDeg,
                          self->ref_age_sec_ >= AUTO_TUNER_OSC_REF_SETTLE_SEC);

    /* ESC 窗口结算（R1 内收：窗口拍数按 windowSec/dt 换算，计数器自维护） */
    if (self->p_.dt > 0.0) {
        const double wb = self->p_.windowSec / self->p_.dt + 0.5;
        winBeats = (uint32_t)(1.0 > wb ? 1.0 : wb);
    } else {
        winBeats = 3000u;
    }
    if (++self->win_counter_ >= winBeats) {
        self->win_counter_ = 0;
        auto_tuner_settle_window(self, &in->id);
    }

    /* ESC 扰动注入（P11：窗口运行期间实际施加到增益的载波；不持久化） */
    Kp = self->cur_kp_; Kd = self->cur_kd_;
    if (self->baseline_established_) auto_tuner_esc_dither(self, &Kp, &Kd);
    cmd.Kp = Kp; cmd.Kd = Kd;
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

/* 模式生命周期钩子（P9 的完整版）：切出自动模式时调用——停用并清空测量状态
 * （窗口/解调累积/HPF/梯度），保留基线增益与基线估计。旧 disable() 只翻标志位，
 * 手动操舵期间的旧测量会混进下一窗口，此处根治。 */
static inline void auto_tuner_suspend(auto_tuner_t* self) {
    self->enabled_ = false;
    auto_tuner_rebase_esc(self);  /* 清测量状态（保留 baseline_kp_/baseline_kd_） */
    self->win_counter_ = 0;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* AUTO_TUNER_H */
