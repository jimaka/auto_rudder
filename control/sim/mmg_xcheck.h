/* mmg_xcheck.h
 * MMG 内核开环操纵性试验驱动（交叉验证/单测共用，保证两处口径一致）
 *   35° 恒舵旋回指标：进距 advance、战术直径 tactical、定常直径 Ds、定常 r'、定常 u
 *   IMO Z 形（z/z）：第一/第二超越角、换舷次数
 * 开环直驱舵机（不进控制器），固定 dt=0.02 s，与仿真闭环同节拍。
 * C99 header-only：全部函数为 static inline
 */
#ifndef MMG_XCHECK_H
#define MMG_XCHECK_H

#include <string.h>

#include "mmg_plant.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MMG_XCHECK_DT 0.02

typedef struct {
    double advance_m;          /* ψ 转 90° 时沿初始航向的进距 */
    double tactical_m;         /* ψ 转 180° 时垂直初始航向的横距（|y|） */
    double steady_diameter_m;  /* 定常旋回直径 2·u/|r|（末 60 s 均值） */
    double r_prime_steady;     /* 定常 r' = r·Lpp/u */
    double u_steady_mps;       /* 定常 u */
    double heading_total_deg;  /* 累计转首角（去卷绕，带符号） */
    int    finite;             /* 全程数值有限 */
} mmg_turn_metrics_t;

static inline mmg_turn_metrics_t mmg_xcheck_turn(mmg_plant_t* pl, double rudder_deg,
                                                 double seconds) {
    mmg_turn_metrics_t m;
    memset(&m, 0, sizeof m);
    m.finite = 1;
    {
        double psiRaw = 0.0;
        int i90 = 0, i180 = 0;
        double sumU = 0.0, sumR = 0.0;
        long nSteady = 0;
        const long steps = (long)(seconds / MMG_XCHECK_DT);
        long k;
        for (k = 0; k < steps; ++k) {
            const double t = k * MMG_XCHECK_DT;
            mmg_plant_step(pl, rudder_deg, MMG_XCHECK_DT);
            psiRaw += pl->s.r * MMG_XCHECK_DT * AR_RAD2DEG;
            if (!isfinite(pl->s.psi) || pl->fault_) { m.finite = 0; break; }
            if (!i90 && fabs(psiRaw) >= 90.0)  { i90 = 1;  m.advance_m = pl->s.x; }
            if (!i180 && fabs(psiRaw) >= 180.0) { i180 = 1; m.tactical_m = fabs(pl->s.y); }
            if (t >= seconds - 60.0) { sumU += pl->s.u; sumR += pl->s.r; ++nSteady; }
        }
        m.heading_total_deg = psiRaw;
        if (nSteady > 0) {
            const double uS = sumU / (double)nSteady;
            const double rS = sumR / (double)nSteady;
            m.u_steady_mps = uS;
            m.r_prime_steady = rS * pl->p.Lpp / uS;
            m.steady_diameter_m = 2.0 * uS / fabs(rS);
        }
    }
    return m;
}

typedef struct {
    double first_overshoot_deg;   /* 第一超越角（首段接近段之后的同向峰值超出量） */
    double second_overshoot_deg;  /* 第二超越角（反向侧峰值超出量） */
    int    switches;              /* 已执行换舷次数 */
    int    finite;
} mmg_zigzag_metrics_t;

/* IMO Z 形：δ 目标 +z 起步，ψ 达 ±z 即反向；记录前两段超越角。
 * 舵角经舵机动态（非瞬时切换），与实船试验口径一致。 */
static inline mmg_zigzag_metrics_t mmg_xcheck_zigzag(mmg_plant_t* pl, double z_deg,
                                                     double seconds) {
    mmg_zigzag_metrics_t m;
    memset(&m, 0, sizeof m);
    m.finite = 1;
    {
        double psiRaw = 0.0;
        double target = z_deg;
        double legExtreme = 0.0;
        int leg = 0;  /* 0=首段接近段（不计超越角），1=第一超越段，2=第二超越段 */
        const long steps = (long)(seconds / MMG_XCHECK_DT);
        long k;
        for (k = 0; k < steps; ++k) {
            mmg_plant_step(pl, target, MMG_XCHECK_DT);
            psiRaw += pl->s.r * MMG_XCHECK_DT * AR_RAD2DEG;
            if (!isfinite(pl->s.psi) || pl->fault_) { m.finite = 0; break; }
            /* 段内极值跟踪：目标为负说明船仍在 + 侧冲峰（取 max），反之取 min */
            if (leg > 0)
                legExtreme = (target < 0.0)
                           ? (psiRaw > legExtreme ? psiRaw : legExtreme)
                           : (psiRaw < legExtreme ? psiRaw : legExtreme);
            if ((target > 0.0 && psiRaw >= z_deg) || (target < 0.0 && psiRaw <= -z_deg)) {
                if (leg == 1) m.first_overshoot_deg = fabs(legExtreme) - z_deg;
                else if (leg == 2) {
                    m.second_overshoot_deg = fabs(legExtreme) - z_deg;
                    ++m.switches;
                    break;  /* 第二超越角已结算，提前收工 */
                }
                ++leg;
                ++m.switches;
                target = -target;
                legExtreme = psiRaw;
            }
        }
    }
    return m;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MMG_XCHECK_H */
