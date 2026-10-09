/* scenarios.h — 验证矩阵场景定义（对应开发文档 §10.2）
 * C99 header-only：全部函数为 static inline
 *
 * 移植约定：
 *   std::string name      → 定长字符数组 char name[32]（工厂函数内 strncpy 注入）；
 *   返回 std::vector 的工厂函数 → 调用方提供输出数组 + 容量，返回实际写入个数
 *   （容量不足时截断，丢弃超出部分，与 maneuver_sequencer.h 预置序列同约定）。
 */
#ifndef SCENARIOS_H
#define SCENARIOS_H

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    char   name[32];
    double K, T;          /* 船参数 */
    double speedKn;
    int    seaState;
    double stepDeg;
    double holdSec;
    double totalSec;
} scenario_t;

/* RLS 辨识场景：Z 形激励 + 阶跃，验证在线辨识收敛到真值 */
typedef struct {
    char   name[32];
    double K, T;
    double speedKn;
    double totalSec;
} ident_scenario_t;

/* ESC 长期场景：Z 形参考激励使 RLS 辨识收敛，基线建立后跑多个评估窗口；
 * 判 PASS 要求：辨识 valid + 基线建立（ESC 真正启动）+ 增益相对起点移动 + 数值有界 */
typedef struct {
    char   name[32];
    double K, T;
    double speedKn;
    double totalSec;  /* 应 ≥ 数个评估窗口 */
} esc_scenario_t;

/* 六机动形态场景：验证各预置机动序列能完整跑完且不发散 */
typedef struct {
    char   name[32];
    double K, T;
    double speedKn;
    double totalSec;
} maneuver_sim_scenario_t;

/* 全验证矩阵 + 实时性测量 */
typedef struct {
    char   name[32];
    double K, T;
    double speedKn;
    int    seaState;
    double stepDeg;
    bool   withDisturbance;
    double totalSec;
} validation_scenario_t;

/* 写入单个场景条目：name 定长拷贝并兜底 NUL 结尾 */
static inline void scenario_set(scenario_t* s, const char* name, double K, double T,
                                double speedKn, int seaState, double stepDeg,
                                double holdSec, double totalSec) {
    strncpy(s->name, name, sizeof(s->name) - 1);
    s->name[sizeof(s->name) - 1] = '\0';
    s->K        = K;
    s->T        = T;
    s->speedKn  = speedKn;
    s->seaState = seaState;
    s->stepDeg  = stepDeg;
    s->holdSec  = holdSec;
    s->totalSec = totalSec;
}

/* §10.2 验证矩阵：每项跑典型参数与边界参数
 * 海况取 1（基准扰动幅值）：默认不启用扰动时海况不影响结果；
 * 一旦加 --dist 即得到基准强度扰动，--sea 0 则为平静近零扰动
 * out 容量不足时截断；返回实际写入个数（默认矩阵共 3 项） */
static inline size_t scenarios_default_matrix(scenario_t* out, size_t cap) {
    /* 30° 阶跃场景 × 三组船参 */
    size_t n = 0;
    if (n < cap) { scenario_set(&out[n], "step_typical", 0.2, 8.0,  10.0, 1, 30.0, 10.0, 120.0); ++n; }
    if (n < cap) { scenario_set(&out[n], "step_fast",    0.5, 3.0,  10.0, 1, 30.0, 10.0, 120.0); ++n; }
    if (n < cap) { scenario_set(&out[n], "step_slow",    0.1, 20.0, 10.0, 1, 30.0, 10.0, 180.0); ++n; }
    return n;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* SCENARIOS_H */
