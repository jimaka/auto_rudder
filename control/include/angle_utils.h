/* angle_utils.h
 * 角度归一化与差值计算（对应文档 §3.2 角度归一化）
 * C99 header-only：全部函数为 static inline
 */
#ifndef ANGLE_UTILS_H
#define ANGLE_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

#define AR_PI      3.14159265358979323846
#define AR_DEG2RAD (AR_PI / 180.0)
#define AR_RAD2DEG (180.0 / AR_PI)

/* 将角度归一化到 (-π, π]，单位：弧度 */
static inline double ar_normalize_angle_rad(double a) {
    while (a > AR_PI)   a -= 2.0 * AR_PI;
    while (a <= -AR_PI) a += 2.0 * AR_PI;
    return a;
}

/* 将角度归一化到 (-180, 180]，单位：度 */
static inline double ar_normalize_angle_deg(double a) {
    while (a > 180.0)   a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

/* 最小带符号角度差 (ref - act)，结果落在 (-π, π] */
static inline double ar_angle_diff_rad(double ref, double act) {
    return ar_normalize_angle_rad(ref - act);
}

/* 度版本 */
static inline double ar_angle_diff_deg(double ref, double act) {
    return ar_normalize_angle_deg(ref - act);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ANGLE_UTILS_H */
