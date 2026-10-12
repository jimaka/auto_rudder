/* angle_utils.h
 * 角度归一化与差值计算（对应文档 §3.2 角度归一化）
 * C99 header-only：全部函数为 static inline
 */
#ifndef ANGLE_UTILS_H
#define ANGLE_UTILS_H

#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AR_PI      3.14159265358979323846
#define AR_DEG2RAD (AR_PI / 180.0)
#define AR_RAD2DEG (180.0 / AR_PI)

/* 将角度归一化到 (-π, π]，单位：弧度；非有限输入返回 NaN。 */
static inline double ar_normalize_angle_rad(double a) {
    if (!isfinite(a)) return NAN;
    if (a > -AR_PI && a <= AR_PI) return a;
    /* 取余避免大角度反复加减，以及浮点减法不再改变值时的死循环。 */
    a = fmod(a, 2.0 * AR_PI);
    if (a > AR_PI)   a -= 2.0 * AR_PI;
    if (a <= -AR_PI) a += 2.0 * AR_PI;
    return a == 0.0 ? 0.0 : a;
}

/* 将角度归一化到 (-180, 180]，单位：度；非有限输入返回 NaN。 */
static inline double ar_normalize_angle_deg(double a) {
    if (!isfinite(a)) return NAN;
    if (a > -180.0 && a <= 180.0) return a;
    a = fmod(a, 360.0);
    if (a > 180.0)   a -= 360.0;
    if (a <= -180.0) a += 360.0;
    return a == 0.0 ? 0.0 : a;
}

/* 最小带符号角度差 (ref - act)，结果落在 (-π, π] */
static inline double ar_angle_diff_rad(double ref, double act) {
    /* 先归一化各操作数，防止两个有限的大角度相减溢出。 */
    return ar_normalize_angle_rad(ar_normalize_angle_rad(ref) -
                                  ar_normalize_angle_rad(act));
}

/* 度版本 */
static inline double ar_angle_diff_deg(double ref, double act) {
    return ar_normalize_angle_deg(ar_normalize_angle_deg(ref) -
                                  ar_normalize_angle_deg(act));
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ANGLE_UTILS_H */
