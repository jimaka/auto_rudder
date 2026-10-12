// gain_schedule.h
// 增益调度表（对应文档 §3.6 / §3.10.4 按船速分段）
#pragma once

#include <stddef.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// 调度表容量上限：默认表 14 项，取实际需要的 2 倍以上
#define GAIN_SCHEDULE_MAX_POINTS 32

typedef struct {
    double speed_min;   // kn
    double speed_max;   // kn
    int    sea_state;   // 0..3
    double kp;
    double kd;
} gain_point_t;

typedef struct {
    gain_point_t table[GAIN_SCHEDULE_MAX_POINTS];
    size_t       count;
} gain_schedule_t;

/* 同海况按速度严格有序，区间不重叠；允许空表、缺失海况和间隙。 */
static inline bool gain_schedule_validate_table(const gain_point_t* table, size_t count) {
    double last_max[4] = {0.0, 0.0, 0.0, 0.0};
    double last_mid[4] = {0.0, 0.0, 0.0, 0.0};
    bool seen[4] = {false, false, false, false};
    if (count > GAIN_SCHEDULE_MAX_POINTS || (count && !table)) return false;
    for (size_t i = 0; i < count; ++i) {
        const gain_point_t* p = &table[i];
        double mid;
        int sea = p->sea_state;
        if (!isfinite(p->speed_min) || !isfinite(p->speed_max) ||
            p->speed_min < 0.0 || p->speed_min >= p->speed_max || sea < 0 || sea > 3 ||
            !isfinite(p->kp) || p->kp <= 0.0 || !isfinite(p->kd) || p->kd < 0.0)
            return false;
        mid = p->speed_min + 0.5 * (p->speed_max - p->speed_min);
        if (seen[sea] && (p->speed_min < last_max[sea] || mid <= last_mid[sea])) return false;
        last_max[sea] = p->speed_max;
        last_mid[sea] = mid;
        seen[sea] = true;
    }
    return true;
}

// 显式初始化：填入默认分段表
static inline void gain_schedule_init(gain_schedule_t* self) {
    // §3.10.4 默认分段（与文档表一致）
    static const gain_point_t defaults[] = {
        // < 4 kn, sea 0~1
        {0.0,   4.0, 0, 2.0, 0.8},
        {0.0,   4.0, 1, 2.0, 0.8},
        // 4~10 kn
        {4.0,  10.0, 0, 1.5, 0.6},
        {4.0,  10.0, 1, 1.5, 0.6},
        {4.0,  10.0, 2, 1.0, 0.4},
        {4.0,  10.0, 3, 1.0, 0.4},
        // 10~18 kn
        {10.0, 18.0, 0, 1.2, 0.5},
        {10.0, 18.0, 1, 1.2, 0.5},
        {10.0, 18.0, 2, 0.9, 0.4},
        {10.0, 18.0, 3, 0.9, 0.4},
        // 18~25 kn
        {18.0, 25.0, 0, 1.0, 0.4},
        {18.0, 25.0, 1, 1.0, 0.4},
        {18.0, 25.0, 2, 0.7, 0.3},
        {18.0, 25.0, 3, 0.7, 0.3}
    };
    self->count = sizeof(defaults) / sizeof(defaults[0]);
    memcpy(self->table, defaults, sizeof(defaults));
}

// 按船速与海况查询，速度维中点锚定线性插值（P5 整改：消除段切换跳变）
// 名义增益落在每段中点 m_i，v 在 [m_i, m_{i+1}] 间线性插值；边界外取首/末段名义值。
static inline void gain_schedule_query(const gain_schedule_t* self,
                                       double speed_kn, int sea_state,
                                       double* kp, double* kd) {
    if (sea_state < 0) sea_state = 0;
    if (sea_state > 3) sea_state = 3;

    const gain_point_t* prev = NULL;
    double prev_mid = 0.0;
    for (size_t i = 0; i < self->count; ++i) {
        const gain_point_t* pt = &self->table[i];
        if (pt->sea_state != sea_state) continue;
        const double mid = pt->speed_min + 0.5 * (pt->speed_max - pt->speed_min);

        // 低于最低段中点 → 取首段名义值
        if (prev == NULL) {
            if (speed_kn <= mid) { *kp = pt->kp; *kd = pt->kd; return; }
            prev = pt;
            prev_mid = mid;
            continue;
        }

        // 在相邻中点间插值；单次遍历，原 vector 时代"避免控制周期内额外分配内存"的考量在定长数组下已不再适用。
        if (speed_kn <= mid) {
            const double span = mid - prev_mid;
            // validate 已保证同海况中点严格递增，span==0 不可达，判 0 仅作除零兜底
            const double f = (span > 0.0) ? (speed_kn - prev_mid) / span : 0.0;
            *kp = prev->kp + f * (pt->kp - prev->kp);
            *kd = prev->kd + f * (pt->kd - prev->kd);
            return;
        }
        prev = pt;
        prev_mid = mid;
    }

    if (prev == NULL) { *kp = 1.0; *kd = 0.5; return; }
    // 高于最高段中点（NaN 也落入兜底）→ 取末段名义值
    *kp = prev->kp; *kd = prev->kd;
}

// 整表只读访问，条目数由 gain_schedule_table_count 返回
static inline const gain_point_t* gain_schedule_table(const gain_schedule_t* self) {
    return self->table;
}

static inline size_t gain_schedule_table_count(const gain_schedule_t* self) {
    return self->count;
}

// P5 配套：允许标定结果或仿真场景替换整表（开发文档 §4.4）
// 非法表返回 false，完整保留旧表；t=NULL,n=0 明确设置空表。
static inline bool gain_schedule_set_table(gain_schedule_t* self,
                                           const gain_point_t* t, size_t n) {
    if (!gain_schedule_validate_table(t, n)) return false;
    if (n) memmove(self->table, t, n * sizeof(gain_point_t));
    self->count = n;
    return true;
}

#ifdef __cplusplus
}
#endif
