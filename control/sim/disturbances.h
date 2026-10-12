/* disturbances.h
 * 仿真扰动注入（对应开发文档 §10.2）
 *   恒值风致力矩（等效舵角）+ 0.1 Hz 波浪 + ψ/r 白噪声
 * C99 header-only：全部函数为 static inline
 */
#ifndef DISTURBANCES_H
#define DISTURBANCES_H

#include <math.h>
#include <stdint.h>

#include "angle_utils.h"  /* AR_PI：与 M_PI 同值的双精度字面量 */

#ifdef __cplusplus
extern "C" {
#endif

/* 简易确定性伪随机（避免依赖 <random>，便于跨平台复现） */
static inline double disturbances_lcg(uint32_t* s) {
    *s = *s * 1664525u + 1013904223u;
    return (*s >> 8) * (1.0 / 16777216.0) - 0.5;  /* [-0.5, 0.5) */
}

typedef struct {
    double windDeg;           /* 等效恒值风致力矩（舵角 deg），海况 1 基准幅值，默认 2.0 */
    double waveAmp;           /* 波浪幅值（等效舵角 deg），海况 1 基准幅值，默认 1.0 */
    double waveFreq;          /* 波浪角频率 (rad/s)，默认 0.1 Hz = 0.1*2*π */
    double headingNoiseSigma; /* ψ 量测噪声均匀峰值 (deg)（均匀分布 [-峰值,峰值]，非高斯 σ），海况 1 基准幅值，默认 0.2 */
    double rateNoiseSigma;    /* r 量测噪声均匀峰值 (deg/s)（同上，非高斯 σ），海况 1 基准幅值，默认 0.1 */
    uint32_t seed;            /* LCG 种子，默认 12345 */

    double wavePhase;         /* 波浪相位 (rad)，默认 0.0 */

    double sea_factor_;       /* 海况扰动强度因子；未显式设置时按海况 1 基准(=1.0)，
                                 保持历史默认行为（原 private 成员 seaFactor_） */
} disturbances_t;

/* 默认初始化（对应原 C++ 默认成员初始化值） */
static inline void disturbances_init(disturbances_t* self) {
    self->windDeg = 2.0;
    self->waveAmp = 1.0;
    self->waveFreq = 0.1 * 2 * AR_PI;  /* 0.1 Hz（AR_PI 与 M_PI 同值） */
    self->headingNoiseSigma = 0.2;
    self->rateNoiseSigma = 0.1;
    self->seed = 12345u;
    self->wavePhase = 0.0;
    self->sea_factor_ = 1.0;
}

/* 海况 → 扰动强度映射（唯一定义处）：
 *   sea 0 = 平静，扰动幅值 ×0（近零扰动）
 *   sea 1 = 基准 ×1（= 历史固定幅值，既有默认运行结果保持可比）
 *   sea 2 = ×2，sea 3 及以上 = ×3 */
static inline double disturbances_sea_factor(int sea_state) {
    if (sea_state <= 0) return 0.0;
    if (sea_state == 1) return 1.0;
    if (sea_state == 2) return 2.0;
    return 3.0;
}

/* 由仿真器在每次运行前按场景海况调用 */
static inline void disturbances_set_sea_state(disturbances_t* self, int sea_state) {
    self->sea_factor_ = disturbances_sea_factor(sea_state);
}

/* 等效扰动舵角（叠加到本船输入） */
static inline double disturbances_disturb_angle(const disturbances_t* self, double t) {
    return self->sea_factor_ * (self->windDeg + self->waveAmp * sin(self->waveFreq * t + self->wavePhase));
}

/* 给量测加噪（注意：无论海况因子如何都推进 LCG，保持随机序列确定性一致） */
static inline double disturbances_noisy_heading(disturbances_t* self, double psi_true) {
    return psi_true + self->sea_factor_ * self->headingNoiseSigma * disturbances_lcg(&self->seed) * 2.0;
}
static inline double disturbances_noisy_rate(disturbances_t* self, double r_true) {
    return r_true + self->sea_factor_ * self->rateNoiseSigma * disturbances_lcg(&self->seed) * 2.0;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* DISTURBANCES_H */
