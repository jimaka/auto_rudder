/* param_store.h
 * 参数存储与 CRC 校验（对应文档 §3.9.8 / §3.10.9）
 *   P8 整改：
 *   - 逐字段显式小端序列化，CRC 范围排除 crc 字段自身，消除填充字节依赖
 *   - 新增区块 D（增益调度表）
 *   - save 自动填 timestamp（注入时钟函数，便于测试）
 *   - load 后 validateRange() 物理范围检查
 *   纯算法层：实际 EEPROM/Flash 读写由 BSP 层注入（IO 接口）
 *
 * C 移植说明：
 *   - 依赖 gain_schedule.h 提供的 gain_point_t（增益调度表行类型）
 *   - std::function 回调改为函数指针 + void* user 上下文（三个回调共用一个 user）
 *   - std::vector<GainPoint> schedTable 改为内嵌定长数组 + sched_table_count
 */
#pragma once
#include "gain_schedule.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* sched_table 容量：§3.10.4 默认调度表共 14 行，取 2 倍以上余量 */
#define PARAM_STORE_MAX_SCHED_POINTS 32

/* serialize 最大字节数：[8×double 区块A/B/C][version u32][timestamp u32][schedCount u32][sched 表] */
#define PARAM_STORE_MAX_PAYLOAD_SIZE (8*8 + 4*3 + PARAM_STORE_MAX_SCHED_POINTS*(8*4 + 4))

/* load 读取缓冲上限（与原实现一致：最大支持 4096 字节） */
#define PARAM_STORE_LOAD_BUF_SIZE 4096

/* CRC32 (IEEE 802.3 多项式 0xEDB88320) */
static inline uint32_t param_store_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

/* 小端写入工具（内部使用：调用方须保证 buf 剩余空间足够，serialize 已预先检查容量） */
static inline void param_store_write_le_u32(uint8_t* buf, size_t* off, uint32_t v) {
    for (int i = 0; i < 4; ++i) buf[*off + (size_t)i] = (uint8_t)((v >> (8*i)) & 0xFFu);
    *off += 4;
}
static inline void param_store_write_le_f64(uint8_t* buf, size_t* off, double v) {
    uint64_t u;
    memcpy(&u, &v, sizeof(u));
    for (int i = 0; i < 8; ++i) buf[*off + (size_t)i] = (uint8_t)((u >> (8*i)) & 0xFFu);
    *off += 8;
}
static inline bool param_store_read_le_u32(const uint8_t* buf, size_t len, size_t* off, uint32_t* out) {
    if (*off > len || len - *off < 4) return false;
    *out = 0;
    for (int i = 0; i < 4; ++i) *out |= (uint32_t)buf[*off + (size_t)i] << (8*i);
    *off += 4;
    return true;
}
static inline bool param_store_read_le_f64(const uint8_t* buf, size_t len, size_t* off, double* out) {
    if (*off > len || len - *off < 8) return false;
    uint64_t u = 0;
    for (int i = 0; i < 8; ++i) u |= (uint64_t)buf[*off + (size_t)i] << (8*i);
    memcpy(out, &u, sizeof(*out));
    *off += 8;
    return true;
}

/* 控制参数集（与 EEPROM 区块 A~D 对应） */
typedef struct {
    /* 区块 A：舵角标定 */
    double rudder_zero;      /* N0 */
    double rudder_left;      /* NL */
    double rudder_right;     /* NR */
    double ddot_max;         /* 舵速限幅 (deg/s) */
    /* 区块 B：模型参数 */
    double k;
    double t;
    /* 区块 C：PD 增益 */
    double kp;
    double kd;
    /* 区块 D：增益调度表（P8 新增），内嵌定长数组，有效行数为 sched_table_count */
    gain_point_t sched_table[PARAM_STORE_MAX_SCHED_POINTS];
    size_t   sched_table_count;
    /* 元信息 */
    uint32_t version;
    uint32_t timestamp;
    uint32_t crc;
} control_params_t;

/* 默认参数（按值返回，对应原结构体默认成员初始化）
 * 契约：默认参数（k=0、t=0）不满足 control_params_validate_range()，仅作 load 失败后的
 * 运行时回退，param_store_save() 一律拒绝保存；需持久化的 EEPROM 安全组须为标定产物。 */
static inline control_params_t control_params_default_params(void) {
    control_params_t p;
    memset(&p, 0, sizeof(p));
    p.rudder_zero = 0.0;
    p.rudder_left = 0.0;
    p.rudder_right = 0.0;
    p.ddot_max = 10.0;
    p.k = 0.0;
    p.t = 0.0;
    p.kp = 1.0;
    p.kd = 0.5;
    p.sched_table_count = 0;
    p.version = 0;
    p.timestamp = 0;
    p.crc = 0;
    return p;
}

static inline void control_params_init(control_params_t* self) {
    *self = control_params_default_params();
}

/* P8 整改：逐字段显式序列化（不含 crc 字段）
 * 格式：[8×double 区块A/B/C][version u32][timestamp u32][schedCount u32][sched 表]
 * buf 容量不足时返回 0（不写完整数据），否则返回写入字节数 */
static inline size_t control_params_serialize(const control_params_t* self, uint8_t* buf, size_t cap) {
    if (!self || !buf || self->sched_table_count > PARAM_STORE_MAX_SCHED_POINTS) return 0;
    const size_t need = 8*8 + 4*3 + self->sched_table_count*(8*4 + 4);
    if (cap < need) return 0;
    size_t off = 0;
    param_store_write_le_f64(buf, &off, self->rudder_zero);
    param_store_write_le_f64(buf, &off, self->rudder_left);
    param_store_write_le_f64(buf, &off, self->rudder_right);
    param_store_write_le_f64(buf, &off, self->ddot_max);
    param_store_write_le_f64(buf, &off, self->k);
    param_store_write_le_f64(buf, &off, self->t);
    param_store_write_le_f64(buf, &off, self->kp);
    param_store_write_le_f64(buf, &off, self->kd);
    param_store_write_le_u32(buf, &off, self->version);
    param_store_write_le_u32(buf, &off, self->timestamp);
    param_store_write_le_u32(buf, &off, (uint32_t)self->sched_table_count);
    for (size_t i = 0; i < self->sched_table_count; ++i) {
        const gain_point_t* pt = &self->sched_table[i];
        param_store_write_le_f64(buf, &off, pt->speed_min);
        param_store_write_le_f64(buf, &off, pt->speed_max);
        param_store_write_le_u32(buf, &off, (uint32_t)pt->sea_state);
        param_store_write_le_f64(buf, &off, pt->kp);
        param_store_write_le_f64(buf, &off, pt->kd);
    }
    return off;
}

/* 计算并写入 CRC（CRC 范围为 serialize() 的全部字节，不含 crc 字段自身） */
static inline bool control_params_update_crc(control_params_t* self) {
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    size_t n = control_params_serialize(self, buf, sizeof(buf));
    if (!n) return false;
    self->crc = param_store_crc32(buf, n);
    return true;
}

/* 校验 CRC（当前 crc 字段与重算值比对） */
static inline bool control_params_verify_crc(const control_params_t* self) {
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    size_t n = control_params_serialize(self, buf, sizeof(buf));
    return n != 0 && param_store_crc32(buf, n) == self->crc;
}

/* P8 整改：物理范围检查 */
static inline bool control_params_validate_range(const control_params_t* self) {
    if (!self || self->sched_table_count > PARAM_STORE_MAX_SCHED_POINTS) return false;
    if (!isfinite(self->rudder_zero) || !isfinite(self->rudder_left) || !isfinite(self->rudder_right)) return false;
    if (!isfinite(self->ddot_max) || self->ddot_max < 1.0 || self->ddot_max > 30.0) return false;
    if (!isfinite(self->k) || self->k <= 0.0 || self->k > 2.0) return false;
    if (!isfinite(self->t) || self->t < 1.0 || self->t > 60.0) return false;
    if (!isfinite(self->kp) || self->kp <= 0.0) return false;
    if (!isfinite(self->kd) || self->kd < 0.0) return false;
    return gain_schedule_validate_table(self->sched_table, self->sched_table_count);
}

/* P8 整改：从字节流反序列化（不含 crc），off 输出消耗字节数，返回是否格式完整
 * 调度表行数超过 PARAM_STORE_MAX_SCHED_POINTS 时返回 false
 *（本实现 save 产生的数据不会超过该容量，仅可能由外部/损坏数据触发） */
static inline bool control_params_deserialize_into_(control_params_t* self, const uint8_t* buf, size_t len, size_t* off) {
    if (!param_store_read_le_f64(buf, len, off, &self->rudder_zero)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->rudder_left)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->rudder_right)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->ddot_max)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->k)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->t)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->kp)) return false;
    if (!param_store_read_le_f64(buf, len, off, &self->kd)) return false;
    if (!param_store_read_le_u32(buf, len, off, &self->version)) return false;
    if (!param_store_read_le_u32(buf, len, off, &self->timestamp)) return false;
    uint32_t n = 0;
    if (!param_store_read_le_u32(buf, len, off, &n)) return false;
    if (n > PARAM_STORE_MAX_SCHED_POINTS) return false;
    self->sched_table_count = 0;
    for (uint32_t i = 0; i < n; ++i) {
        gain_point_t pt;
        if (!param_store_read_le_f64(buf, len, off, &pt.speed_min)) return false;
        if (!param_store_read_le_f64(buf, len, off, &pt.speed_max)) return false;
        uint32_t ss = 0;
        if (!param_store_read_le_u32(buf, len, off, &ss)) return false;
        pt.sea_state = (int)ss;
        if (!param_store_read_le_f64(buf, len, off, &pt.kp)) return false;
        if (!param_store_read_le_f64(buf, len, off, &pt.kd)) return false;
        self->sched_table[self->sched_table_count++] = pt;
    }
    return true;
}

/* 失败不部分覆盖调用方的参数或读取游标。 */
static inline bool control_params_deserialize_from(control_params_t* self, const uint8_t* buf, size_t len, size_t* off) {
    control_params_t candidate = control_params_default_params();
    size_t pos;
    if (!self || !buf || !off) return false;
    pos = *off;
    if (!control_params_deserialize_into_(&candidate, buf, len, &pos)) return false;
    *self = candidate;
    *off = pos;
    return true;
}

/* 便捷封装：从完整 payload 反序列化（off 从 0 起） */
static inline bool control_params_deserialize(control_params_t* self, const uint8_t* buf, size_t len) {
    size_t off = 0;
    return control_params_deserialize_from(self, buf, len, &off);
}

/* 参数存储抽象：注入读写接口 + 时钟（函数指针 + void* user 上下文，三个回调共用 user） */
typedef bool (*param_store_read_fn)(uint8_t* buf, size_t len, void* user);
typedef bool (*param_store_write_fn)(const uint8_t* buf, size_t len, void* user);
typedef uint32_t (*param_store_clock_fn)(void* user);

typedef struct {
    param_store_read_fn  read;
    param_store_write_fn write;
    param_store_clock_fn clock;  /* 可为 NULL（save 不填时间戳） */
    void* user;
} param_store_t;

static inline void param_store_init(param_store_t* self,
                                    param_store_read_fn read_fn,
                                    param_store_write_fn write_fn,
                                    param_store_clock_fn clock_fn,
                                    void* user) {
    self->read = read_fn;
    self->write = write_fn;
    self->clock = clock_fn;
    self->user = user;
}

/* 保存：范围检查（不合格整体拒绝，含默认参数）→ 填时间戳 → 版本号 +1 → 计算 CRC → 写入 [payload][crc u32] */
static inline bool param_store_save(param_store_t* self, control_params_t* p) {
    control_params_t candidate;
    uint8_t full[PARAM_STORE_MAX_PAYLOAD_SIZE + 4];
    size_t off;
    if (!self || !self->write || !control_params_validate_range(p)) return false;
    candidate = *p;
    if (self->clock) candidate.timestamp = self->clock(self->user);
    candidate.version += 1;
    if (!control_params_update_crc(&candidate)) return false;
    off = control_params_serialize(&candidate, full, sizeof(full));
    if (!off) return false;
    param_store_write_le_u32(full, &off, candidate.crc);
    if (!self->write(full, off, self->user)) return false;
    *p = candidate;  /* 只有写成功才提交版本/时间戳/CRC；Flash 掉电事务由 BSP 保证。 */
    return true;
}

/* 加载：读取 → 反序列化 payload → 读 crc → 校验 */
static inline bool param_store_load(param_store_t* self, control_params_t* p) {
    /* 先读一个足够大的缓冲（最大支持 4096 字节） */
    uint8_t full[PARAM_STORE_LOAD_BUF_SIZE];
    control_params_t candidate = control_params_default_params();
    if (!self || !self->read || !p) return false;
    memset(full, 0, sizeof(full));
    if (!self->read(full, sizeof(full), self->user)) return false;
    /* 反序列化 payload（不含末尾 4 字节 crc），off 输出消耗字节数 */
    size_t off = 0;
    if (!control_params_deserialize_from(&candidate, full, sizeof(full), &off)) return false;
    /* 末尾 4 字节为 crc */
    if (off + 4 > sizeof(full)) return false;
    uint32_t stored_crc = 0;
    for (int i = 0; i < 4; ++i) stored_crc |= (uint32_t)full[off + (size_t)i] << (8*i);
    candidate.crc = stored_crc;
    if (!control_params_verify_crc(&candidate)) return false;
    *p = candidate;
    return true;
}

#ifdef __cplusplus
} /* extern "C" */
#endif
