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

typedef struct {
    pd_controller_params_t p_;
    double prev_err_;
    double prev_deriv_;
    double prev_out_;
    bool   first_;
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

/* 内部工具：输出量化（原 private 方法 quantize） */
static inline double pd_controller_quantize_(const pd_controller_t* self, double v) {
    return round(v / self->p_.quant) * self->p_.quant;
}

static inline void pd_controller_reset(pd_controller_t* self) {
    self->prev_err_ = 0.0;
    self->prev_deriv_ = 0.0;
    self->prev_out_ = 0.0;
    self->first_ = true;
}

/* P11 整改：dt/quant 非法值防护（dt≤0 → 微分除零产生 Inf；quant≤0 → 量化除零产生 NaN） */
static inline void pd_controller_set_params(pd_controller_t* self,
                                            const pd_controller_params_t* p) {
    self->p_ = *p;
    if (self->p_.dt <= 0.0) self->p_.dt = PD_CONTROLLER_MIN_DT;
    if (self->p_.quant <= 0.0) self->p_.quant = PD_CONTROLLER_MIN_QUANT;
    pd_controller_reset(self);
}

static inline const pd_controller_params_t* pd_controller_params(const pd_controller_t* self) {
    return &self->p_;
}

/* 默认构造：填默认参数并清零内部状态 */
static inline void pd_controller_init(pd_controller_t* self) {
    pd_controller_params_t p = pd_controller_default_params();
    pd_controller_set_params(self, &p);
}

/* 带参数构造（对应原 explicit PdController(const Params&)） */
static inline void pd_controller_init_params(pd_controller_t* self,
                                             const pd_controller_params_t* p) {
    pd_controller_set_params(self, p);
}

/* P1 整改：轻量增益/周期设置，不清内部状态（供增益调度每周期调用） */
static inline void pd_controller_set_gains(pd_controller_t* self, double Kp, double Kd) {
    self->p_.Kp = Kp;
    self->p_.Kd = Kd;
}

static inline void pd_controller_set_dt(pd_controller_t* self, double dt) {
    if (dt > 0.0) self->p_.dt = dt;  /* P11 整改：拒绝非法 dt */
}

/* 用实际舵角初始化舵速限幅基准（上电/切模式时调用，避免从 0 爬升产生跳变） */
static inline void pd_controller_init_baseline(pd_controller_t* self, double rudder_act) {
    self->prev_out_ = rudder_act;
}

/* 公开限幅工具（供机动序列 RUDDER 段复用，P7 整改）
 * 更新 prev_out_ 以保证连续调用时舵速限幅基准连续推进
 */
static inline double pd_controller_saturate(pd_controller_t* self, double v) {
    if (v >  self->p_.dMax) v =  self->p_.dMax;
    if (v < -self->p_.dMax) v = -self->p_.dMax;
    {
        const double maxDelta = self->p_.ddMax * self->p_.dt;
        const double dv = v - self->prev_out_;
        double q;
        if (dv >  maxDelta) v = self->prev_out_ + maxDelta;
        if (dv < -maxDelta) v = self->prev_out_ - maxDelta;
        q = pd_controller_quantize_(self, v);
        self->prev_out_ = q;  /* 推进基准 */
        return q;
    }
}

/* 输入：期望航向、实际航向（度）
 * 输出：目标舵角（度）
 */
static inline double pd_controller_update(pd_controller_t* self,
                                          double heading_ref, double heading_act) {
    /* §3.2 角度归一化的航向误差 */
    const double e = ar_angle_diff_deg(heading_ref, heading_act);

    /* §3.7 误差死区 */
    if (fabs(e) < self->p_.deadzone) {
        /* 死区内目标 0，但仍经 saturate() 舵速限幅回中——
         * P11 整改：直接跳 0 会绕过 ddMax（如 35°→0° 瞬时跳变）
         */
        self->prev_err_ = e;
        return pd_controller_saturate(self, 0.0);
    }

    {
        /* §3.7 带滤波的微分（一阶低通） */
        double derivRaw;
        double alpha, deriv, out;
        double maxDelta, delta;

        if (self->first_) {
            derivRaw = 0.0;
            self->first_ = false;
        } else {
            derivRaw = (e - self->prev_err_) / self->p_.dt;
        }
        alpha = 1.0 / (1.0 + self->p_.tau / self->p_.dt);
        deriv = alpha * derivRaw + (1.0 - alpha) * self->prev_deriv_;

        /* §3.2 PD 控制律 */
        out = self->p_.Kp * e + self->p_.Kd * deriv;

        /* §3.3 舵角限幅 */
        if (out >  self->p_.dMax) out =  self->p_.dMax;
        if (out < -self->p_.dMax) out = -self->p_.dMax;

        /* §3.3 舵速限幅 */
        maxDelta = self->p_.ddMax * self->p_.dt;
        delta = out - self->prev_out_;
        if (delta >  maxDelta) out = self->prev_out_ + maxDelta;
        if (delta < -maxDelta) out = self->prev_out_ - maxDelta;

        /* §3.7 输出量化 */
        out = pd_controller_quantize_(self, out);

        self->prev_err_ = e;
        self->prev_deriv_ = deriv;
        self->prev_out_ = out;
        return out;
    }
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* PD_CONTROLLER_H */
