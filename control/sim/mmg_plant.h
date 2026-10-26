/* mmg_plant.h
 * MMG 三自由度闭环仿真被控对象（《MMG内核替换详细方案》§3 方程集，
 * 与开源实现 shipmmg（Yasukawa–Yoshimura 2015 标准方法）逐式同源，便于交叉验证）
 *   状态（SI）：u(纵荡 m/s)、v(重心处横荡 m/s)、r(艏摇 rad/s)、
 *              psi(航向 rad)、x/y(位置 m)、delta_act(实际舵角 deg，例外见下)
 *   对外 IO 与 nomoto_plant.h 同口径：舵角/扰动 deg、航向 deg、转首率 deg/s
 *   delta_act 保持 deg 域：舵机子模型逐行移植自 nomoto_plant.h（deg 域），
 *   仅在进入力链前统一 deg→rad，避免双域往返换算引入 ULP 级漂移。
 * C99 header-only：全部函数为 static inline
 */
#ifndef MMG_PLANT_H
#define MMG_PLANT_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <angle_utils.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 参数集：prime 无因次导数 + 有量纲主尺度（默认来源 mmg_params_kvlcc2） */
typedef struct {
    /* 船体主尺度与惯量（SI） */
    double Lpp, B, d, rho, nabla, x_G;
    double m, I_zG, mx, my, Jzz;
    /* 船体水动力导数（prime 无因次） */
    double R0, Xvv, Xvr, Xrr, Xvvvv;
    double Yv, Yr, Yvvv, Yvvr, Yvrr, Yrrr;
    double Nv, Nr, Nvvv, Nvvr, Nvrr, Nrrr;
    /* 螺旋桨（xP 为 /Lpp 无因次） */
    double Dp, tP, wP0, xP;
    double k0, k1, k2;
    /* 舵与船-舵干涉（xR/xH/lR 为 /Lpp 无因次；gammaR_minus/plus 按 β_R 符号分段） */
    double AR, HR, tR, aH, xH, xR, lR;
    double eps, kappa, gammaR_minus, gammaR_plus, f_alpha;
    /* 舵机（与 nomoto_plant.h 同口径默认值） */
    double tauS, ddotMax, dMax;
    /* 服务工况与数值保护 */
    double u0;    /* 服务航速 (m/s) */
    double nps0;  /* 服务桨转速 (rps) */
    double uMin;  /* 低速保护阈值 (m/s)，默认 0.05*u0 */
} mmg_params_t;

/* 状态（全 SI；v 为重心处横荡速度，力求解时 v_m = v - r*x_G；
 * delta_act 例外保持 deg 域——舵机与 IO 的同域口径，见头注） */
typedef struct {
    double u, v, r;        /* m/s, m/s, rad/s */
    double psi, x, y;      /* rad, m, m */
    double delta_act;      /* deg */
} mmg_state_t;

typedef struct {
    mmg_params_t p;
    mmg_state_t  s;
    double nps;            /* 当前桨转速 (rps)，阶段一取常值 p.nps0 */
    /* 诊断计数（只读观测，不进控制环） */
    unsigned long beta_overflow_;  /* |β|>20° 的累计拍数 */
    bool          fault_;          /* 本步非有限回滚标志 */
    /* 力/力矩级扰动预留（阶段三环境模块用），默认 0 */
    double fx_dist, fy_dist, fn_dist;
} mmg_plant_t;

/* KVLCC2（L7 船模）参数集：数值与 shipmmg 测试夹具逐项一致
 * （参数源自 Yasukawa–Yoshimura 2015 公开值；适用 Fr≈0.142） */
static inline void mmg_params_kvlcc2(mmg_params_t* p) {
    p->Lpp = 7.00; p->B = 1.27; p->d = 0.46;
    p->rho = 1025.0; p->nabla = 3.27; p->x_G = 0.25;
    p->m = p->rho * p->nabla;
    p->I_zG = p->rho * p->nabla * (0.25 * p->Lpp) * (0.25 * p->Lpp);
    /* 附加质量/惯量：prime 值 × ½ρL²d / ½ρL⁴d */
    p->mx  = 0.5 * p->rho * p->Lpp * p->Lpp * p->d * 0.022;
    p->my  = 0.5 * p->rho * p->Lpp * p->Lpp * p->d * 0.223;
    p->Jzz = 0.5 * p->rho * p->Lpp * p->Lpp * p->Lpp * p->Lpp * p->d * 0.011;
    /* 船体导数（prime） */
    p->R0 = 0.022;
    p->Xvv = -0.040; p->Xvr = 0.002; p->Xrr = 0.011; p->Xvvvv = 0.771;
    p->Yv = -0.315; p->Yr = 0.083;
    p->Yvvv = -1.607; p->Yvvr = 0.379; p->Yvrr = -0.391; p->Yrrr = 0.008;
    p->Nv = -0.137; p->Nr = -0.049;
    p->Nvvv = -0.030; p->Nvvr = -0.294; p->Nvrr = 0.055; p->Nrrr = -0.013;
    /* 桨 */
    p->Dp = 0.216; p->tP = 0.220; p->wP0 = 0.40; p->xP = -0.690;
    p->k0 = 0.2931; p->k1 = -0.2753; p->k2 = -0.1385;
    /* 舵 */
    p->AR = 0.0539; p->HR = 0.345;
    p->tR = 0.387; p->aH = 0.312; p->xH = -0.464; p->xR = -0.500; p->lR = -0.710;
    p->eps = 1.09; p->kappa = 0.50;
    p->gammaR_minus = 0.395; p->gammaR_plus = 0.640; p->f_alpha = 2.747;
    /* 舵机（沿用 nomoto_plant.h 默认值） */
    p->tauS = 0.3; p->ddotMax = 10.0; p->dMax = 35.0;
    /* 服务工况（夹具值：u0 = 2.29×0.512 kn→m/s，n=17.95 rps） */
    p->u0 = 2.29 * 0.512;
    p->nps0 = 17.95;
    p->uMin = 0.05 * p->u0;
}

/* fast 压力测试变体：线性导数定向摄动（Yv×1.2、Yr→0.15、Nv×0.75），
 * 使航向稳定判别量 D'=Yv'Nr'−Nv'(Yr'−m'−mx')>0（等效 T>0） */
static inline void mmg_params_kvlcc2_fast(mmg_params_t* p) {
    mmg_params_kvlcc2(p);
    p->Yv *= 1.2; p->Yr = 0.15; p->Nv *= 0.75;
}

/* slow 压力测试变体：Yv×0.9、Nr×1.3（响应更迟钝，仍弱不稳定） */
static inline void mmg_params_kvlcc2_slow(mmg_params_t* p) {
    mmg_params_kvlcc2(p);
    p->Yv *= 0.9; p->Nr *= 1.3;
}

/* 有限性 + 关键量程 + 质量阵行列式 > 0（量纲/数量级错误挡在 init 前） */
static inline bool mmg_params_validate(const mmg_params_t* p) {
    const double B_ = p->I_zG + p->Jzz + p->x_G * p->x_G * p->m;
    const double det = B_ * (p->m + p->my) - p->x_G * p->x_G * p->m * p->m;
    return isfinite(p->Lpp) && p->Lpp > 0.0
        && isfinite(p->d) && p->d > 0.0
        && isfinite(p->rho) && p->rho > 0.0
        && isfinite(p->m) && p->m > 0.0
        && isfinite(p->I_zG) && p->I_zG > 0.0
        && isfinite(p->mx) && p->mx >= 0.0
        && isfinite(p->my) && p->my > 0.0
        && isfinite(p->Jzz) && p->Jzz >= 0.0
        && isfinite(p->Dp) && p->Dp > 0.0
        && isfinite(p->HR) && p->HR > 0.0
        && isfinite(p->AR) && p->AR > 0.0
        && isfinite(p->k0) && p->k0 > 0.0
        && isfinite(p->f_alpha) && p->f_alpha > 0.0
        && isfinite(p->tauS) && p->tauS > 0.0
        && isfinite(p->ddotMax) && p->ddotMax > 0.0
        && isfinite(p->dMax) && p->dMax > 0.0
        && isfinite(p->u0) && p->u0 > 0.0
        && isfinite(p->nps0) && p->nps0 > 0.0
        && isfinite(p->uMin) && p->uMin > 0.0 && p->uMin < p->u0
        && isfinite(det) && det > 0.0;
}

/* 初始化：非法参数回退 KVLCC2 默认（对齐 nomoto_identifier 的 N-03 范式）；
 * u0_mps/nps 覆盖服务工况（<=0 或非有限时取参数表值），并同步回参数表副本 */
static inline void mmg_plant_init(mmg_plant_t* self, const mmg_params_t* p,
                                  double u0_mps, double nps) {
    mmg_params_t fb;
    if (p == NULL || !mmg_params_validate(p)) {
        mmg_params_kvlcc2(&fb);
        self->p = fb;
    } else {
        self->p = *p;
    }
    if (!isfinite(u0_mps) || u0_mps <= 0.0) u0_mps = self->p.u0;
    if (!isfinite(nps) || nps <= 0.0) nps = self->p.nps0;
    self->p.u0 = u0_mps;
    self->p.nps0 = nps;
    self->nps = nps;
    self->s.u = u0_mps; self->s.v = 0.0; self->s.r = 0.0;
    self->s.psi = 0.0; self->s.x = 0.0; self->s.y = 0.0; self->s.delta_act = 0.0;
    self->beta_overflow_ = 0;
    self->fault_ = false;
    self->fx_dist = 0.0; self->fy_dist = 0.0; self->fn_dist = 0.0;
}

/* 复位（语义对齐 nomoto_plant_reset）：速度回服务初值、位姿清零、
 * 航向置 psi_0_deg、诊断计数清零；参数不动 */
static inline void mmg_plant_reset(mmg_plant_t* self, double psi_0_deg) {
    self->s.u = self->p.u0; self->s.v = 0.0; self->s.r = 0.0;
    self->s.psi = psi_0_deg * AR_DEG2RAD;
    self->s.x = 0.0; self->s.y = 0.0; self->s.delta_act = 0.0;
    self->nps = self->p.nps0;
    self->beta_overflow_ = 0;
    self->fault_ = false;
}

/* ---- 状态访问（供 simulator.h 分发助手调用，单位换算集中于此） ---- */
static inline double mmg_plant_psi_deg(const mmg_plant_t* self) {
    return self->s.psi * AR_RAD2DEG;
}
static inline double mmg_plant_rate_deg_s(const mmg_plant_t* self) {
    return self->s.r * AR_RAD2DEG;
}
static inline double mmg_plant_rudder_deg(const mmg_plant_t* self) {
    return self->s.delta_act;
}
static inline double mmg_plant_u_mps(const mmg_plant_t* self) { return self->s.u; }
static inline double mmg_plant_v_mps(const mmg_plant_t* self) { return self->s.v; }
static inline double mmg_plant_x_m(const mmg_plant_t* self)   { return self->s.x; }
static inline double mmg_plant_y_m(const mmg_plant_t* self)   { return self->s.y; }
static inline double mmg_plant_nps(const mmg_plant_t* self)   { return self->nps; }

/* ---- 内部辅助（尾随下划线 = 模块内部，使用方不得依赖） ---- */

/* 舵机：deg 域，逐行对齐 nomoto_plant.h:52-57（一阶惯性 + 舵速/舵角双限幅） */
static inline double mmg_servo_step_deg_(const mmg_params_t* p, double delta_act_deg,
                                         double rudder_deg, double dt) {
    double ddot = (rudder_deg - delta_act_deg) / p->tauS;
    if (ddot >  p->ddotMax) ddot =  p->ddotMax;
    if (ddot < -p->ddotMax) ddot = -p->ddotMax;
    delta_act_deg += ddot * dt;
    if (delta_act_deg >  p->dMax) delta_act_deg =  p->dMax;
    if (delta_act_deg < -p->dMax) delta_act_deg = -p->dMax;
    return delta_act_deg;
}

/* 船体水动力（方案 §3.3 三阶多项式） */
static inline void mmg_hull_forces_(const mmg_params_t* p, double Ue,
                                    double vd, double rd,
                                    double* XH, double* YH, double* NH) {
    const double fbase = 0.5 * p->rho * p->Lpp * p->d * Ue * Ue;
    const double nbase = fbase * p->Lpp;
    *XH = fbase * (-p->R0 + p->Xvv * vd * vd + p->Xvr * vd * rd + p->Xrr * rd * rd
                   + p->Xvvvv * vd * vd * vd * vd);
    *YH = fbase * (p->Yv * vd + p->Yr * rd + p->Yvvv * vd * vd * vd
                   + p->Yvvr * vd * vd * rd + p->Yvrr * vd * rd * rd
                   + p->Yrrr * rd * rd * rd);
    *NH = nbase * (p->Nv * vd + p->Nr * rd + p->Nvvv * vd * vd * vd
                   + p->Nvvr * vd * vd * rd + p->Nvrr * vd * rd * rd
                   + p->Nrrr * rd * rd * rd);
}

/* 桨推力（方案 §3.4：J→K_T 二次拟合；nps<=0 时 J=0） */
static inline void mmg_prop_(const mmg_params_t* p, double u, double wP,
                             double nps, double* XP, double* J, double* KT) {
    const double Jv = (nps > 0.0) ? (1.0 - wP) * u / (nps * p->Dp) : 0.0;
    const double KTq = p->k0 + p->k1 * Jv + p->k2 * Jv * Jv;
    const double Dp2 = p->Dp * p->Dp;
    *J = Jv;
    *KT = KTq;
    *XP = (1.0 - p->tP) * p->rho * KTq * nps * nps * Dp2 * Dp2;
}

/* 舵力链（方案 §3.5：β_R→γ_R 分段→v_R/u_R→α_R→F_N→X_R,Y_R,N_R） */
static inline void mmg_rudder_forces_(const mmg_params_t* p, double U, double u,
                                      double wP, double beta, double rd,
                                      double J, double KT, double nps,
                                      double delta_eff_rad,
                                      double* XR, double* YR, double* NR) {
    const double eta = p->Dp / p->HR;
    const double betaR = beta - p->lR * rd;
    const double gammaR = (betaR < 0.0) ? p->gammaR_minus : p->gammaR_plus;
    const double vR = U * gammaR * betaR;
    double uR, UR, alphaR, FN, accel;
    if (J == 0.0) {
        /* 桨尾流保底式（shipmmg 同源：nps=0 或零进速 bollard 工况） */
        const double q = p->kappa * p->eps * 8.0 * p->k0 * nps * nps
                         * p->Dp * p->Dp * p->Dp * p->Dp / AR_PI;
        uR = sqrt(eta * q * q);
    } else {
        accel = 1.0 + p->kappa * (sqrt(1.0 + 8.0 * KT / (AR_PI * J * J)) - 1.0);
        uR = u * (1.0 - wP) * p->eps * sqrt(eta * accel * accel + (1.0 - eta));
    }
    UR = sqrt(uR * uR + vR * vR);
    alphaR = delta_eff_rad - atan2(vR, uR);
    FN = 0.5 * p->AR * p->rho * p->f_alpha * UR * UR * sin(alphaR);
    *XR = -(1.0 - p->tR) * FN * sin(delta_eff_rad);
    *YR = -(1.0 + p->aH) * FN * cos(delta_eff_rad);
    *NR = -(p->xR + p->aH * p->xH) * p->Lpp * FN * cos(delta_eff_rad);
}

/* 一步推进：rudder_deg 指令舵角(deg)、dt 步长(s)、disturb_deg 等效扰动舵角(deg)
 * 返回推进后的航向 psi(deg)（契约对齐 nomoto_plant_step_disturb，调用方可忽略）
 * 执行序列（方案图 14 ①~⑩）：IO 换算→舵机→扰动叠加→运动学预处理→
 * 船体力→桨推力→舵力链→合力消元→欧拉积分→位姿积分与收尾 */
static inline double mmg_plant_step_disturb(mmg_plant_t* self, double rudder_deg,
                                            double dt, double disturb_deg) {
    const mmg_params_t* p = &self->p;
    const mmg_state_t s0 = self->s;   /* 有限性回滚锚点 */
    double XH, YH, NH, XP, XR, YR, NR, J, KT;
    double vm, U, Ue, beta, vd, rd, wP, delta_eff_deg, delta_eff_rad;
    double du, dv, dr, B_, ur_;

    /* ② 舵机（deg 域） */
    self->s.delta_act = mmg_servo_step_deg_(p, self->s.delta_act, rudder_deg, dt);
    /* ③ 扰动叠加（与 nomoto_plant.h:60 同口径） */
    delta_eff_deg = self->s.delta_act + disturb_deg;
    delta_eff_rad = delta_eff_deg * AR_DEG2RAD;

    /* ④ 运动学预处理（低速保护：U<uMin 时角度量取零、力按 Ue=uMin 评估） */
    vm = self->s.v - self->s.r * p->x_G;
    U  = sqrt(self->s.u * self->s.u + vm * vm);
    Ue = U > p->uMin ? U : p->uMin;
    if (U > p->uMin) {
        beta = asin(-vm / U);
        vd = self->s.v / Ue;
        rd = self->s.r * p->Lpp / Ue;
    } else {
        beta = 0.0; vd = 0.0; rd = 0.0;
    }
    if (fabs(beta) > 20.0 * AR_DEG2RAD) ++self->beta_overflow_;

    /* ⑤ 船体力 */
    mmg_hull_forces_(p, Ue, vd, rd, &XH, &YH, &NH);
    /* ⑥ 桨推力（操纵伴流指数修正） */
    wP = p->wP0 * exp(-4.0 * (beta - p->xP * rd) * (beta - p->xP * rd));
    mmg_prop_(p, self->s.u, wP, self->nps, &XP, &J, &KT);
    /* ⑦ 舵力链 */
    mmg_rudder_forces_(p, Ue, self->s.u, wP, beta, rd, J, KT, self->nps,
                       delta_eff_rad, &XR, &YR, &NR);
    /* 力/力矩级扰动预留入口（默认 0） */
    XH += self->fx_dist; YH += self->fy_dist; NH += self->fn_dist;

    /* ⑧ 合力组装 + 质量阵消元（含 x_G 耦合，方案 §3.2 显式解） */
    B_  = p->I_zG + p->Jzz + p->x_G * p->x_G * p->m;
    ur_ = self->s.u * self->s.r;
    du = ((XH + XR + XP) + (p->m + p->my) * self->s.v * self->s.r
          + p->x_G * p->m * self->s.r * self->s.r) / (p->m + p->mx);
    dv = (p->x_G * p->x_G * p->m * p->m * ur_
          - (NH + NR) * p->x_G * p->m
          + ((YH + YR) - (p->m + p->mx) * ur_) * B_)
         / (B_ * (p->m + p->my) - p->x_G * p->x_G * p->m * p->m);
    dr = (NH + NR - p->x_G * p->m * (dv + ur_)) / B_;

    /* ⑨ 欧拉积分（顺序更新，与 nomoto_plant.h:62-63 同风格） */
    self->s.u += du * dt;
    self->s.v += dv * dt;
    self->s.r += dr * dt;
    /* ⑩ 位姿积分 + 航向归一化 (-π,π] */
    self->s.x += (self->s.u * cos(self->s.psi) - self->s.v * sin(self->s.psi)) * dt;
    self->s.y += (self->s.u * sin(self->s.psi) + self->s.v * cos(self->s.psi)) * dt;
    self->s.psi = ar_normalize_angle_rad(self->s.psi + self->s.r * dt);

    /* 有限性回滚：任一分量非有限则回滚到本步入口并置 fault_ */
    if (!isfinite(self->s.u) || !isfinite(self->s.v) || !isfinite(self->s.r)
        || !isfinite(self->s.psi) || !isfinite(self->s.x) || !isfinite(self->s.y)
        || !isfinite(self->s.delta_act)) {
        self->s = s0;
        self->fault_ = true;
    }
    return self->s.psi * AR_RAD2DEG;
}

/* 无扰动单步（对齐 nomoto_plant_step 的 disturb=0.0 调用形式） */
static inline double mmg_plant_step(mmg_plant_t* self, double rudder_deg, double dt) {
    return mmg_plant_step_disturb(self, rudder_deg, dt, 0.0);
}

/* Nomoto 等效桥接（方案 §4.4）：小漂角线性化消去 v 导出 (K,T)。
 * 供 MMG 模式增益标定与辨识观测通道使用；K 单位 (rad/s)/rad（数值同 (deg/s)/deg）。
 * 返回 false 表示线性化退化（U<=0 / nps0<=0 / 稳定判别量 |D| 过小）。
 * 注：KVLCC2 为弱航向不稳定船，等效 T<0 属预期物理结论。 */
static inline bool mmg_nomoto_equivalent(const mmg_params_t* p, double U,
                                         double* K, double* T) {
    double Jv, KTq, eta, uR, accel, ndel;
    double Yv, Yr, Nv, Nr, A, B_, c, D, Kv, Tv;
    if (!isfinite(U) || U <= 0.0 || !isfinite(p->nps0) || p->nps0 <= 0.0) return false;
    /* 直航平衡点舵来流速度（β=0、r'=0、w_P=w_P0） */
    Jv = (1.0 - p->wP0) * U / (p->nps0 * p->Dp);
    KTq = p->k0 + p->k1 * Jv + p->k2 * Jv * Jv;
    eta = p->Dp / p->HR;
    accel = 1.0 + p->kappa * (sqrt(1.0 + 8.0 * KTq / (AR_PI * Jv * Jv)) - 1.0);
    uR = U * (1.0 - p->wP0) * p->eps * sqrt(eta * accel * accel + (1.0 - eta));
    ndel = -(p->xR + p->aH * p->xH) * p->Lpp
           * 0.5 * p->rho * p->AR * uR * uR * p->f_alpha;  /* 每 rad 舵角 */
    /* prime → 有量纲折算（力导数 ×½ρLdU/½ρL²dU，力矩导数 ×½ρL²dU/½ρL³dU） */
    Yv = p->Yv * 0.5 * p->rho * p->Lpp * p->d * U;
    Yr = p->Yr * 0.5 * p->rho * p->Lpp * p->Lpp * p->d * U;
    Nv = p->Nv * 0.5 * p->rho * p->Lpp * p->Lpp * p->d * U;
    Nr = p->Nr * 0.5 * p->rho * p->Lpp * p->Lpp * p->Lpp * p->d * U;
    A = p->m + p->my;
    B_ = p->I_zG + p->Jzz + p->x_G * p->x_G * p->m;
    c = Yr - (p->m + p->mx) * U;
    D = Yv * Nr - Nv * c;
    if (!isfinite(D) || fabs(D) < 1e-12) return false;
    Kv = Yv * ndel / (Nv * c - Yv * Nr);
    Tv = -(Yv * B_ + Nr * A) / D + A / Yv;
    if (!isfinite(Kv) || !isfinite(Tv)) return false;
    *K = Kv;
    *T = Tv;
    return true;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MMG_PLANT_H */
