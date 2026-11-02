/* maneuver_sequencer.h
 * 机动航段序列框架（对应文档 §4.2 通用机动调度框架）
 *   支持航向跟踪 / 固定舵角两种模式
 *   触发条件：航向到达 / 时间 / 转向率
 *   预置：Circles / Williamson / U-Turn / Zigzag / Cloverleaf / Search
 * C99 header-only：全部函数为 static inline
 *
 * std::vector<Leg> 移植约定：
 *   序列器内嵌定长数组 maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS] + leg_count；
 *   预置构造函数（williamson/u_turn/zigzag/...）改为向调用方提供的输出数组写入，
 *   返回实际写入的段数（输出容量不足时截断，丢弃超出部分）。
 */
#ifndef MANEUVER_SEQUENCER_H
#define MANEUVER_SEQUENCER_H

#include "angle_utils.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 航段数组容量上限。
 * 预置序列最大需求：zigzag(N=5, returnToStart)=11 段、search(cycles=6)=12 段，
 * 取 32（≥2 倍裕量）；set_legs 与各预置构造函数在超出容量时截断（见各自注释）。 */
#define MANEUVER_SEQUENCER_MAX_LEGS 32

/* 航段模式（原 Leg::Mode） */
typedef enum {
    MANEUVER_LEG_MODE_HEADING = 0,
    MANEUVER_LEG_MODE_RUDDER
} maneuver_leg_mode_t;

/* 切段触发条件（原 Leg::Trigger） */
typedef enum {
    MANEUVER_LEG_TRIGGER_HEADING_REACHED = 0,
    MANEUVER_LEG_TRIGGER_TIME,
    MANEUVER_LEG_TRIGGER_RATE,
    MANEUVER_LEG_TRIGGER_NONE
} maneuver_leg_trigger_t;

/* 机动航段（原 struct Leg） */
typedef struct {
    maneuver_leg_mode_t    mode;      /* HEADING: 航向跟踪 / RUDDER: 固定舵角 */
    double                 target;    /* HEADING: 目标航向(deg) / RUDDER: 目标舵角(deg) */
    maneuver_leg_trigger_t trigger;   /* 切段触发条件 */
    double                 threshold; /* HEADING_REACHED: 累计航向变化(deg) / TIME: 时长(s) / RATE: 转向率(deg/s) */
    int                    next;      /* 下一段索引，-1 表示结束 */
} maneuver_leg_t;

/* 原 Leg 的默认成员初始化（mode=HEADING, target=0, trigger=NONE, threshold=0, next=-1） */
static inline maneuver_leg_t maneuver_leg_default(void) {
    maneuver_leg_t l;
    l.mode      = MANEUVER_LEG_MODE_HEADING;
    l.target    = 0.0;
    l.trigger   = MANEUVER_LEG_TRIGGER_NONE;
    l.threshold = 0.0;
    l.next      = -1;
    return l;
}

/* update 输出：当前段指令（原 ManeuverSequencer::Cmd）
 *   mode==HEADING 时返回 (target, NaN) 由 PD 跟踪 —— 实际字段为 (is_heading=true, heading=target, rudder=0)
 *   mode==RUDDER  时返回 (NaN, target) 直接输出舵角 —— (is_heading=false, heading=0, rudder=target) */
typedef struct {
    bool   is_heading;
    double heading; /* 期望航向(deg) */
    double rudder;  /* 期望舵角(deg) */
} maneuver_sequencer_cmd_t;

/* 机动航段序列器（原 class ManeuverSequencer） */
typedef struct {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    size_t         leg_count;
    int            idx;
    double         leg_elapsed;
    double         cum_heading;
    double         last_heading;
    bool           first;
    bool           done;
} maneuver_sequencer_t;

/* 原默认构造：空序列，done=true */
static inline void maneuver_sequencer_init(maneuver_sequencer_t* self) {
    memset(self->legs, 0, sizeof(self->legs));
    self->leg_count    = 0;
    self->idx          = 0;
    self->leg_elapsed  = 0.0;
    self->cum_heading  = 0.0;
    self->last_heading = 0.0;
    self->first        = true;
    self->done         = true;
}

/* 原 setLegs(vector)：拷贝航段并复位运行状态。
 * n 超过 MANEUVER_SEQUENCER_MAX_LEGS 时截断（只保留前 MAX_LEGS 段）。
 * legs 为 NULL 时按空序列处理（leg_count=0，done=true）。 */
static inline void maneuver_sequencer_set_legs(maneuver_sequencer_t* self,
                                               const maneuver_leg_t* legs, size_t n) {
    size_t count = n;
    if (count > MANEUVER_SEQUENCER_MAX_LEGS) count = MANEUVER_SEQUENCER_MAX_LEGS;
    if (!legs) count = 0;
    if (count > 0) memcpy(self->legs, legs, count * sizeof(maneuver_leg_t));
    self->leg_count    = count;
    self->idx          = 0;
    self->leg_elapsed  = 0.0;
    self->cum_heading  = 0.0;
    self->last_heading = 0.0;
    self->first        = true;
    self->done         = (count == 0);
}

static inline bool maneuver_sequencer_done(const maneuver_sequencer_t* self) {
    return self->done;
}

static inline int maneuver_sequencer_current_index(const maneuver_sequencer_t* self) {
    return self->idx;
}

/* 原 legs() 访问器：返回航段数组指针，配套 maneuver_sequencer_leg_count 取段数 */
static inline const maneuver_leg_t* maneuver_sequencer_legs(const maneuver_sequencer_t* self) {
    return self->legs;
}

static inline size_t maneuver_sequencer_leg_count(const maneuver_sequencer_t* self) {
    return self->leg_count;
}

/* 输入：实际航向(deg)、实际转向率(deg/s)、dt(s)
 * 输出：当前段指令 [期望航向(deg), 期望舵角(deg)]
 *       mode==HEADING 时 is_heading=true  由 PD 跟踪
 *       mode==RUDDER  时 is_heading=false 直接输出舵角 */
static inline maneuver_sequencer_cmd_t maneuver_sequencer_update(maneuver_sequencer_t* self,
                                                                 double heading_act,
                                                                 double rate_act,
                                                                 double dt) {
    maneuver_sequencer_cmd_t cmd;
    if (self->done || self->idx < 0 || self->idx >= (int)self->leg_count) {
        cmd.is_heading = false; cmd.heading = 0.0; cmd.rudder = 0.0;
        return cmd;
    }

    if (self->first) { self->last_heading = heading_act; self->first = false; }

    /* 累计航向变化（带符号最小差） */
    const double dh = ar_angle_diff_deg(heading_act, self->last_heading);
    self->cum_heading  += dh;
    self->last_heading  = heading_act;
    self->leg_elapsed  += dt;

    const maneuver_leg_t* cur = &self->legs[self->idx];
    bool advance = false;
    switch (cur->trigger) {
        case MANEUVER_LEG_TRIGGER_HEADING_REACHED:
            /* P12 整改：触发方向敏感——cumHeading 必须沿 threshold 的符号方向
             * 达到其幅值才切段（cum·thr ≥ thr²）。旧逻辑 |cum|≥|thr| 无方向：
             * 反舵后船舶因惯性仍沿旧转向顺漂，cum 继续按旧方向增长，
             * 会在真正转向新方向之前把航段"预触发"。 */
            if (self->cum_heading * cur->threshold >= cur->threshold * cur->threshold) advance = true;
            break;
        case MANEUVER_LEG_TRIGGER_TIME:
            if (self->leg_elapsed >= cur->threshold) advance = true;
            break;
        case MANEUVER_LEG_TRIGGER_RATE:
            if (fabs(rate_act) <= cur->threshold) advance = true;
            break;
        case MANEUVER_LEG_TRIGGER_NONE:
            break;
    }

    if (cur->mode == MANEUVER_LEG_MODE_HEADING) {
        cmd.is_heading = true;
        cmd.heading    = cur->target;
        cmd.rudder     = 0.0;
    } else {
        cmd.is_heading = false;
        cmd.heading    = 0.0;
        cmd.rudder     = cur->target;
    }

    if (advance) {
        /* 切段时清零累计量 */
        self->leg_elapsed = 0.0;
        self->cum_heading = 0.0;
        self->idx         = cur->next;
        if (self->idx < 0 || self->idx >= (int)self->leg_count) self->done = true;
    }
    return cmd;
}

/* ===== 预置机动序列 =====
 * 原接口返回 std::vector<Leg>；现统一为向调用方输出数组 out（容量 cap）写入，
 * 返回实际写入的段数；cap 不足时截断（丢弃超出容量的航段）。
 * 参数非法时返回 0（与 search 同款校验）：out 为 NULL、参数非有限、
 * 舵角/周期为零或负、阈值符号与舵向不一致等退化输入会产生 NaN 舵令、
 * 永不切段或瞬间刷段的序列，一律拒绝。
 * C 无默认参数，原默认值需在调用处显式给出：
 *   williamson: d_max=25.0
 *   u_turn:     right=true, d_max=25.0
 *   zigzag:     dz=10.0, phiz=10.0, n=5, return_to_start=false
 *   circles:    d_cmd=15.0, total_deg=360.0
 *   cloverleaf: t_leg=30.0, d_max=20.0
 *   search:     t0=30.0, dt=10.0, cycles=6, d_max=20.0
 */

/* §4.4 Williamson Turn：+δ_max 至 Δψ=+60° → -δ_max 至 Δψ=-180° → 保持 ψ0+180°
 * P12 整改：阈值带符号，符号须与本段舵向一致（反舵段为负，防止顺漂预触发） */
static inline size_t maneuver_sequencer_williamson(maneuver_leg_t* out, size_t cap,
                                                   double psi0, double d_max) {
    size_t n = 0;
    if (!out || !isfinite(psi0) || !isfinite(d_max) || d_max == 0.0) return 0;
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_RUDDER,  +d_max, MANEUVER_LEG_TRIGGER_HEADING_REACHED,   60.0,  1}; out[n++] = l; }
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_RUDDER,  -d_max, MANEUVER_LEG_TRIGGER_HEADING_REACHED, -180.0,  2}; out[n++] = l; }
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_HEADING, ar_normalize_angle_deg(psi0 + 180.0), MANEUVER_LEG_TRIGGER_NONE, 0.0, -1}; out[n++] = l; }
    return n;
}

/* §4.5 U-Turn：P7 整改——转向段用 RUDDER 恒舵角，转满 180° 后保持目标航向
 * P12 整改：阈值符号随转向方向（right 为正、left 为负） */
static inline size_t maneuver_sequencer_u_turn(maneuver_leg_t* out, size_t cap,
                                               double psi0, bool right, double d_max) {
    const double tgt = ar_normalize_angle_deg(psi0 + (right ? 180.0 : -180.0));
    size_t n = 0;
    if (!out || !isfinite(psi0) || !isfinite(d_max) || d_max == 0.0) return 0;
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_RUDDER,  right ? +d_max : -d_max, MANEUVER_LEG_TRIGGER_HEADING_REACHED, right ? 180.0 : -180.0, 1}; out[n++] = l; }
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_HEADING, tgt,                      MANEUVER_LEG_TRIGGER_NONE,           0.0,                    -1}; out[n++] = l; }
    return n;
}

/* §4.6 Zigzag：±δ_z 与 ±φ_z 交替 n 次
 * P12 整改：阈值符号随本段舵向交替（±φ_z），防止反舵顺漂预触发；
 *           重新启用 psi0——return_to_start 保持段目标回到 psi0（旧实现硬编码 0°） */
static inline size_t maneuver_sequencer_zigzag(maneuver_leg_t* out, size_t cap,
                                               double psi0, double dz, double phiz,
                                               int n, bool return_to_start) {
    size_t count = 0;
    bool positive = true;
    const int total_legs = 2 * n + (return_to_start ? 1 : 0);
    int i;
    /* dz/phiz 必须同号（P12：阈值符号与舵向一致才可达），异号或为零的阈值永不触发 */
    if (!out || !isfinite(psi0) || !isfinite(dz) || !isfinite(phiz) ||
        dz == 0.0 || phiz == 0.0 || (dz < 0.0) != (phiz < 0.0) || n <= 0) return 0;
    for (i = 0; i < 2 * n; ++i) {
        maneuver_leg_t l = maneuver_leg_default();
        l.mode      = MANEUVER_LEG_MODE_RUDDER;
        l.target    = positive ? +dz : -dz;
        l.trigger   = MANEUVER_LEG_TRIGGER_HEADING_REACHED;
        l.threshold = positive ? +phiz : -phiz;
        l.next      = (i + 1 < total_legs) ? (i + 1) : -1;
        if (count < cap) out[count++] = l;
        positive = !positive;
    }
    if (return_to_start) {
        maneuver_leg_t hold = maneuver_leg_default();
        hold.mode      = MANEUVER_LEG_MODE_HEADING;
        hold.target    = psi0;  /* P12 整改：保持目标 = 起始航向 psi0 */
        hold.trigger   = MANEUVER_LEG_TRIGGER_NONE;
        hold.threshold = 0.0;
        hold.next      = -1;
        if (count < cap) out[count++] = hold;
    }
    return count;
}

/* §4.3 Circles：恒定转向率闭环（这里以 RUDDER 等效恒舵角实现）
 * P12 整改：阈值符号随舵向（d_cmd 为负时左转，阈值为负） */
static inline size_t maneuver_sequencer_circles(maneuver_leg_t* out, size_t cap,
                                                double d_cmd, double total_deg) {
    size_t n = 0;
    if (!out || !isfinite(d_cmd) || d_cmd == 0.0 ||
        !isfinite(total_deg) || total_deg <= 0.0) return 0;
    if (n < cap) { maneuver_leg_t l = {MANEUVER_LEG_MODE_RUDDER, d_cmd, MANEUVER_LEG_TRIGGER_HEADING_REACHED, (d_cmd >= 0.0) ? total_deg : -total_deg, -1}; out[n++] = l; }
    return n;
}

/* §4.7 Cloverleaf：4×(转向 270° + 直航 t_leg)
 * P7 整改：转向段改 RUDDER 恒舵角 + 显式 270° 航向变化阈值
 * 几何整改：四个转向段必须同向（文档 §4.7 图示四叶均为 +270°）。
 *   同向时第 k 段直航目标航向 = ψ0 + 270°·k (mod 360°)，与出转航向一致；
 *   总航向变化 4×270° = 1080°，净回 ψ0，四叶图案闭合。
 *   若转向方向交替，出转航向只有 ψ0 与 ψ0+270° 两个取值，
 *   直航目标与船舶实际航向脱节（如船在 ψ0 而目标 ψ0+180°），飞不出四叶形。
 * d_max 取负值时整体换向（左转四叶），直航目标随之镜像。 */
static inline size_t maneuver_sequencer_cloverleaf(maneuver_leg_t* out, size_t cap,
                                                   double psi0, double t_leg, double d_max) {
    const double dir = (d_max >= 0.0) ? 1.0 : -1.0;  /* 转向方向由 d_max 符号决定 */
    size_t count = 0;
    int i;
    if (!out || !isfinite(psi0) || !isfinite(t_leg) || t_leg <= 0.0 ||
        !isfinite(d_max) || d_max == 0.0) return 0;
    for (i = 0; i < 4; ++i) {
        /* 转向段：恒舵角，累计航向变化达 270° 切下一段（四段同向）
         * P12 整改：阈值带符号 dir·270°，与舵向一致（左转四叶为 -270°） */
        maneuver_leg_t turn = maneuver_leg_default();
        turn.mode      = MANEUVER_LEG_MODE_RUDDER;
        turn.target    = d_max;
        turn.trigger   = MANEUVER_LEG_TRIGGER_HEADING_REACHED;
        turn.threshold = dir * 270.0;
        turn.next      = 2 * i + 1;
        if (count < cap) out[count++] = turn;

        /* 直航段：保持出转航向 t_leg 秒（= ψ0 + dir·270°·(i+1)） */
        {
            maneuver_leg_t straight = maneuver_leg_default();
            straight.mode      = MANEUVER_LEG_MODE_HEADING;
            straight.target    = ar_normalize_angle_deg(psi0 + dir * 270.0 * (i + 1));
            straight.trigger   = MANEUVER_LEG_TRIGGER_TIME;
            straight.threshold = t_leg;
            straight.next      = (i < 3) ? (2 * i + 2) : -1;
            if (count < cap) out[count++] = straight;
        }
    }
    return count;
}

/* §4.8 Search：扩张方搜，边长递增，每边后按舵角符号转 90°
 * P7 整改：转向段改 RUDDER 恒舵角 + 显式 90° 航向变化阈值 */
static inline size_t maneuver_sequencer_search(maneuver_leg_t* out, size_t cap,
                                               double psi0, double t0, double dt,
                                               int cycles, double d_max) {
    size_t count = 0;
    double hdg = psi0;
    int idx = 0;
    int c;
    const double turn_angle = d_max > 0.0 ? 90.0 : -90.0;
    if (!out || !isfinite(psi0) || !isfinite(d_max) || d_max == 0.0 ||
        !isfinite(t0) || t0 <= 0.0 || !isfinite(dt) || dt < 0.0 ||
        cycles <= 0 || (size_t)cycles > cap / 2 ||
        !isfinite(t0 + (cycles - 1.0) * dt)) return 0;
    for (c = 0; c < cycles; ++c) {
        const double t = t0 + c * dt;
        /* 直航 */
        maneuver_leg_t straight = maneuver_leg_default();
        straight.mode      = MANEUVER_LEG_MODE_HEADING;
        straight.target    = hdg;
        straight.trigger   = MANEUVER_LEG_TRIGGER_TIME;
        straight.threshold = t;
        straight.next      = idx + 1;
        if (count < cap) out[count++] = straight;
        ++idx;
        /* 计划航向与转向阈值采用相同符号，支持左右镜像。 */
        hdg = ar_normalize_angle_deg(hdg + turn_angle);
        {
            maneuver_leg_t turn = maneuver_leg_default();
            turn.mode      = MANEUVER_LEG_MODE_RUDDER;
            turn.target    = +d_max;
            turn.trigger   = MANEUVER_LEG_TRIGGER_HEADING_REACHED;
            turn.threshold = turn_angle;
            turn.next      = (c < cycles - 1) ? (idx + 1) : -1;
            if (count < cap) out[count++] = turn;
            ++idx;
        }
    }
    return count;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MANEUVER_SEQUENCER_H */
