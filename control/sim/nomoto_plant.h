/* nomoto_plant.h
 * 闭环仿真被控对象（对应开发文档 §10.2）
 *   Nomoto 一阶：T·dr + r = K·δ_act
 *   舵机一阶惯性 + 舵速物理限幅
 *   状态：r_(转向率 deg/s)、psi_(航向 deg)、delta_act_(实际舵角 deg)
 * C99 header-only：全部函数为 static inline
 */
#ifndef NOMOTO_PLANT_H
#define NOMOTO_PLANT_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double K;        /* 旋回性指数 (1/s)，默认 0.2 */
    double T;        /* 追随性指数 (s)，默认 8.0 */
    double tauS;     /* 舵机一阶时间常数 (s)，默认 0.3 */
    double ddotMax;  /* 舵速物理限幅 (deg/s)，默认 10.0 */
    double dMax;     /* 舵角物理限幅 (deg)，默认 35.0 */

    double r_;         /* 转向率 (deg/s) */
    double psi_;       /* 航向 (deg) */
    double delta_act_; /* 实际舵角 (deg) */
} nomoto_plant_t;

/* 初始化（对应原 C++ 默认构造再赋 K/T：其余参数取默认值，状态清零）
 * nomoto_plant_init(self, 0.2, 8.0) 与原默认构造逐字段等价 */
static inline void nomoto_plant_init(nomoto_plant_t* self, double K, double T) {
    self->K = K;
    self->T = T;
    self->tauS = 0.3;
    self->ddotMax = 10.0;
    self->dMax = 35.0;
    self->r_ = 0.0;
    self->psi_ = 0.0;
    self->delta_act_ = 0.0;
}

/* 对应原 reset(double psi0 = 0.0)；C 无默认参数，psi_0 需显式传递 */
static inline void nomoto_plant_reset(nomoto_plant_t* self, double psi_0) {
    self->r_ = 0.0; self->psi_ = psi_0; self->delta_act_ = 0.0;
}

/* 一步推进：rudder_deg 指令舵角(deg)、dt 步长(s)、disturb 等效扰动舵角(deg)
 * 返回推进后的航向 psi_（契约约定返回值，调用方可忽略） */
static inline double nomoto_plant_step_disturb(nomoto_plant_t* self, double rudder_deg,
                                               double dt, double disturb) {
    /* 舵机一阶惯性 + 限幅 */
    double ddot = (rudder_deg - self->delta_act_) / self->tauS;
    if (ddot >  self->ddotMax) ddot =  self->ddotMax;
    if (ddot < -self->ddotMax) ddot = -self->ddotMax;
    self->delta_act_ += ddot * dt;
    if (self->delta_act_ >  self->dMax) self->delta_act_ =  self->dMax;
    if (self->delta_act_ < -self->dMax) self->delta_act_ = -self->dMax;

    /* Nomoto: T·dr + r = K·(delta_act_ + disturb) */
    const double deltaEff = self->delta_act_ + disturb;
    const double dr = (self->K * deltaEff - self->r_) / self->T;
    self->r_ += dr * dt;
    self->psi_ += self->r_ * dt;
    /* 航向归一化到 (-180, 180] */
    while (self->psi_ >  180.0) self->psi_ -= 360.0;
    while (self->psi_ <= -180.0) self->psi_ += 360.0;
    return self->psi_;
}

/* 无扰动单步（对应原 step(deltaCmd, dt) 的默认 disturb=0.0 调用形式） */
static inline double nomoto_plant_step(nomoto_plant_t* self, double rudder_deg, double dt) {
    return nomoto_plant_step_disturb(self, rudder_deg, dt, 0.0);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* NOMOTO_PLANT_H */
