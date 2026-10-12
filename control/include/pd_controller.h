/* pd_controller.h
 * PD 航向控制器（对应文档 §3.2~§3.7）
 *   §3.2 控制律 δ = Kp·e + Kd·de/dt
 *   §3.3 输出限幅 / 舵速限幅
 *   §3.7 微分低通滤波 / 误差死区 / 输出量化
 * C99 header-only：全部函数为 static inline
 */
#ifndef PD_CONTROLLER_H
#define PD_CONTROLLER_H

#include <stdbool.h>
#include <float.h>
#include <math.h>

#include "angle_utils.h"

#ifdef __cplusplus
extern "C" {
#endif

/* P11 整改：非法参数钳位下限 */
#define PD_CONTROLLER_MIN_DT    1e-3
#define PD_CONTROLLER_MIN_QUANT 1e-3

typedef struct {
    double Kp;        /* 比例增益，默认 1.0 */
    double Kd;        /* 微分增益，默认 0.5 */
    double dMax;      /* 舵角限幅 (deg)，默认 35.0 */
    double ddMax;     /* 舵速限幅 (deg/s)，默认 10.0 */
    double deadzone;  /* 误差死区 (deg)，默认 0.3 */
    double tau;       /* 微分滤波时间常数 (s)，默认 0.2 */
    double quant;     /* 输出量化步长 (deg)，默认 0.1 */
    double dt;        /* 控制周期 (s) = 50 Hz，默认 0.02 */
} pd_controller_params_t;

typedef enum {
    PD_CONTROLLER_OK = 0,
    PD_CONTROLLER_INVALID_INPUT,
    PD_CONTROLLER_INVALID_PARAMS,
    PD_CONTROLLER_INFEASIBLE_LIMITS
} pd_controller_status_t;

typedef struct {
    pd_controller_params_t p_;
    double prev_err_;
    double prev_deriv_;
    double prev_out_;
    bool   first_;
    pd_controller_status_t status_;
} pd_controller_t;

/* 默认参数（对应原 C++ Params 的默认成员初始化值） */
static inline pd_controller_params_t pd_controller_default_params(void) {
    pd_controller_params_t p;
    p.Kp = 1.0;
    p.Kd = 0.5;
    p.dMax = 35.0;
    p.ddMax = 10.0;
    p.deadzone = 0.3;
    p.tau = 0.2;
    p.quant = 0.1;
    p.dt = 0.02;
    return p;
}

static inline pd_controller_status_t pd_controller_status(const pd_controller_t* self) {
    return self->status_;
}

static inline void pd_controller_reset(pd_controller_t* self) {
    self->prev_err_ = 0.0;
    self->prev_deriv_ = 0.0;
    self->prev_out_ = 0.0;
    self->first_ = true;
    self->status_ = PD_CONTROLLER_OK;
}

/* 严格校验：若一拍不能移动一个量化格点，就无法同时保证量化、逐拍
 * 舵速限制与持续移动。拒绝这种配置，不以多拍平均舵速替代逐拍约束。 */
static inline pd_controller_status_t pd_controller_validate_params_(const pd_controller_params_t* p) {
    double max_delta;
    if (!p || !isfinite(p->Kp) || !isfinite(p->Kd) ||
        !isfinite(p->dMax) || !isfinite(p->ddMax) ||
        !isfinite(p->deadzone) || !isfinite(p->tau) ||
        !isfinite(p->quant) || !isfinite(p->dt) ||
        p->Kp < 0.0 || p->Kd < 0.0 || p->dMax <= 0.0 || p->ddMax <= 0.0 ||
        p->deadzone < 0.0 || p->tau < 0.0 || p->quant <= 0.0 || p->dt <= 0.0) {
        return PD_CONTROLLER_INVALID_PARAMS;
    }
    max_delta = p->ddMax * p->dt;
    if (!isfinite(max_delta) || !isfinite(p->dMax / p->quant)) {
        return PD_CONTROLLER_INVALID_PARAMS;
    }
    if (p->quant > max_delta || p->quant > p->dMax ||
        /* 格点索引须保留至少一位精度余量；更大比例时相邻整数格点
         * 已无法可靠表示，舍入一次就可能跳过许多个舵速允许步长。 */
        p->dMax / p->quant > 0.5 / DBL_EPSILON) {
        return PD_CONTROLLER_INFEASIBLE_LIMITS;
    }
    return PD_CONTROLLER_OK;
}

/* 失败只更新诊断，保留此前参数及控制状态；调用者须检查返回值。 */
static inline bool pd_controller_try_set_params(pd_controller_t* self,
                                                const pd_controller_params_t* p) {
    self->status_ = pd_controller_validate_params_(p);
    if (self->status_ != PD_CONTROLLER_OK) return false;
    self->p_ = *p;
    pd_controller_reset(self);
    return true;
}

/* 保留旧 void 接口的非正 dt/quant 钳位；完整校验仍可能拒绝配置。
 * 新调用方宜用 try_set_params 获知失败原因。 */
static inline void pd_controller_set_params(pd_controller_t* self,
                                            const pd_controller_params_t* p) {
    pd_controller_params_t candidate;
    if (!p) {
        self->status_ = PD_CONTROLLER_INVALID_PARAMS;
        return;
    }
    candidate = *p;
    if (isfinite(candidate.dt) && candidate.dt <= 0.0) candidate.dt = PD_CONTROLLER_MIN_DT;
    if (isfinite(candidate.quant) && candidate.quant <= 0.0) candidate.quant = PD_CONTROLLER_MIN_QUANT;
    (void)pd_controller_try_set_params(self, &candidate);
}

static inline const pd_controller_params_t* pd_controller_params(const pd_controller_t* self) {
    return &self->p_;
}

/* 默认构造：填默认参数并清零内部状态 */
static inline void pd_controller_init(pd_controller_t* self) {
    self->p_ = pd_controller_default_params();
    pd_controller_reset(self);
}

/* 带参数构造（对应原 explicit PdController(const Params&)） */
static inline void pd_controller_init_params(pd_controller_t* self,
                                             const pd_controller_params_t* p) {
    /* 非法构造参数也必须留下完整、可用的默认控制器。 */
    pd_controller_init(self);
    pd_controller_set_params(self, p);
}

/* P1 整改：轻量增益/周期设置，不清内部状态（供增益调度每周期调用） */
static inline void pd_controller_set_gains(pd_controller_t* self, double Kp, double Kd) {
    if (!isfinite(Kp) || !isfinite(Kd) || Kp < 0.0 || Kd < 0.0) {
        self->status_ = PD_CONTROLLER_INVALID_PARAMS;
        return;
    }
    self->p_.Kp = Kp;
    self->p_.Kd = Kd;
    self->status_ = PD_CONTROLLER_OK;
}

static inline bool pd_controller_try_set_dt(pd_controller_t* self, double dt) {
    pd_controller_params_t candidate = self->p_;
    candidate.dt = dt;
    self->status_ = pd_controller_validate_params_(&candidate);
    if (self->status_ != PD_CONTROLLER_OK) return false;
    self->p_.dt = dt;
    return true;
}

static inline void pd_controller_set_dt(pd_controller_t* self, double dt) {
    (void)pd_controller_try_set_dt(self, dt);
}

/* 无效输入保持上次舵令，丢弃微分历史，恢复首拍不跨故障区间差分。 */
static inline double pd_controller_reject_input_(pd_controller_t* self) {
    self->first_ = true;
    self->prev_deriv_ = 0.0;
    self->status_ = PD_CONTROLLER_INVALID_INPUT;
    return self->prev_out_;
}

/* 用实际舵角初始化舵速限幅基准（上电/切模式/故障恢复时调用，避免从 0 爬升产生跳变） */
static inline void pd_controller_init_baseline(pd_controller_t* self, double rudder_act) {
    if (!isfinite(rudder_act)) {
        (void)pd_controller_reject_input_(self);
        return;
    }
    self->prev_out_ = rudder_act;
    self->status_ = PD_CONTROLLER_OK;
}

/* 公开限幅工具（供机动序列 RUDDER 段复用，P7 整改）
 * 更新 prev_out_ 以保证连续调用时舵速限幅基准连续推进
 */
static inline double pd_controller_saturate(pd_controller_t* self, double v) {
    if (!isfinite(v)) return pd_controller_reject_input_(self);
    {
        const double maxDelta = self->p_.ddMax * self->p_.dt;
        const double lo = fmax(-self->p_.dMax, self->prev_out_ - maxDelta);
        const double hi = fmin(self->p_.dMax, self->prev_out_ + maxDelta);
        const double quant = self->p_.quant;
        /* 只容忍浮点运算的舍入误差，例如 0.6+0.2 略小于 8*0.1；
         * 不额外放宽物理限值，也不先量化再裁剪成非格点输出。 */
        const double lo_eps = fmin(4.0 * DBL_EPSILON * fmax(quant, fabs(lo)), quant * 1e-12);
        const double hi_eps = fmin(4.0 * DBL_EPSILON * fmax(quant, fabs(hi)), quant * 1e-12);
        const double first = ceil((lo - lo_eps) / quant);
        const double last = floor((hi + hi_eps) / quant);
        double index, out, rate_eps;
        if (lo > hi || first > last) {
            self->status_ = PD_CONTROLLER_INFEASIBLE_LIMITS;
            return self->prev_out_;
        }
        v = fmax(lo, fmin(hi, v));
        index = fmax(first, fmin(last, round(v / quant)));
        out = index * quant;
        /* 大基准/小步长时，按绝对舵角放大 epsilon 会掩盖实际超速。
         * 最终检查实际输出；容差至多为单拍步长的 1e-12。若除法或乘法
         * 舍入到了区间外，退回一个格点，仍无可行输出则明确拒绝。 */
        if (out > self->p_.dMax) out = (--index) * quant;
        if (out < -self->p_.dMax) out = (++index) * quant;
        rate_eps = fmin(4.0 * DBL_EPSILON * fmax(fabs(out), fabs(self->prev_out_)),
                        maxDelta * 1e-12);
        if (fabs(out - self->prev_out_) > maxDelta + rate_eps) {
            index += out > self->prev_out_ ? -1.0 : 1.0;
            out = index * quant;
            if (out == self->prev_out_) {
                /* 此尺度下相邻格点的 double 表示已超过单拍步长，
                 * 不能把量化停滞伪装成一次成功输出。 */
                self->status_ = PD_CONTROLLER_INFEASIBLE_LIMITS;
                return self->prev_out_;
            }
        }
        if (!isfinite(out) || fabs(out) > self->p_.dMax ||
            fabs(out - self->prev_out_) > maxDelta + rate_eps) {
            self->status_ = PD_CONTROLLER_INFEASIBLE_LIMITS;
            return self->prev_out_;
        }
        self->prev_out_ = out;
        self->status_ = PD_CONTROLLER_OK;
        return out;
    }
}

/* 输入：期望航向、实际航向（度）
 * 输出：目标舵角（度）
 */
static inline double pd_controller_update(pd_controller_t* self,
                                          double heading_ref, double heading_act) {
    double e;
    if (!isfinite(heading_ref) || !isfinite(heading_act)) {
        return pd_controller_reject_input_(self);
    }
    /* §3.2 角度归一化的航向误差 */
    e = ar_angle_diff_deg(heading_ref, heading_act);
    if (!isfinite(e)) return pd_controller_reject_input_(self);

    {
        /* §3.7 带滤波的微分（一阶低通） */
        double derivRaw;
        double alpha, deriv, out;

        if (self->first_) {
            derivRaw = 0.0;
        } else {
            /* 误差表示跨 ±180° 时仍取最短角变化，避免人为的 360° 跳变。 */
            derivRaw = ar_angle_diff_deg(e, self->prev_err_) / self->p_.dt;
        }
        alpha = 1.0 / (1.0 + self->p_.tau / self->p_.dt);
        deriv = alpha * derivRaw + (1.0 - alpha) * self->prev_deriv_;

        /* §3.2 PD 控制律 */
        /* 死区只覆盖目标舵令；滤波历史仍按真实有效周期推进、衰减。 */
        out = fabs(e) < self->p_.deadzone ? 0.0 : self->p_.Kp * e + self->p_.Kd * deriv;
        if (!isfinite(deriv) || !isfinite(out)) return pd_controller_reject_input_(self);
        out = pd_controller_saturate(self, out);
        if (self->status_ != PD_CONTROLLER_OK) return out;

        self->prev_err_ = e;
        self->prev_deriv_ = deriv;
        self->first_ = false;
        return out;
    }
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* PD_CONTROLLER_H */
