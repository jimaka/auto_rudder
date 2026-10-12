/* nomoto_identifier.h
 * Nomoto 一阶模型在线辨识（对应文档 §3.9.4 Z 形试验辨识 / §3.10.3 RLS 在线辨识）
 *   模型： T·dr + r = K·δ  →  r_k = K·δ_k - (T/Δt)·(r_k - r_{k-1})
 *   回归： φ_k = [δ_k, -(r_k - r_{k-1})/Δt]^T,  y_k = r_k,  θ = [K, T]^T
 *   自降频（架构深化 R1）：nomoto_identifier_update() 可以任意频率调用，内部累计满
 *   beat_sec 才做一次 RLS 拍；差分 Δt 由模块自测（两次 RLS 拍之间的真实间隔），
 *   与调用频率无关。
 *   旧设计把"50 Hz × 1 s"的降频约定放在调用方（计数器 + 改写 params.dt），
 *   调用频率一变差分即静默出错——该语义陷阱已随 params.dt 一并删除。
 *
 * C 移植说明：原 C++ 类 ar::NomotoIdentifier → nomoto_identifier_t；
 * 嵌套类型 NomotoIdentifier::Params → nomoto_identifier_params_t；
 * 访问器 T() 因与 typedef 后缀 _t 冲突，命名为 nomoto_identifier_get_t()
 * （对称起见 K() 命名为 nomoto_identifier_get_k()）。
 */
#ifndef NOMOTO_IDENTIFIER_H
#define NOMOTO_IDENTIFIER_H

#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double lambda;     /* 遗忘因子 */
    double beat_sec;   /* RLS 拍间隔 (s)（P3：降频以减轻 ECU 负担、保证差分信噪比） */
    double delta_min;  /* 激励阈值：舵角 (deg) */
    double r_min;      /* 激励阈值：转向率 (deg/s) */
    double dr_min;     /* 激励阈值：转向加速度 (deg/s²)，保留过零瞬态以辨识 T */
    double p0;         /* 协方差初值（归一化后回归量 O(1)，p0 取 1 量级） */
    /* 回归量归一化尺度（消除 δ 与 dr 量级差导致的 P 矩阵病态） */
    double d_scale;    /* 舵角归一化（deg） */
    double dr_scale;   /* 转向加速度归一化（deg/s²） */
} nomoto_identifier_params_t;

typedef struct {
    nomoto_identifier_params_t params;
    double theta[2];
    double P[2][2];        /* 协方差矩阵（保留数学符号大写 P，避免与 params 字段冲突） */
    double prev_r;         /* 上一次 RLS 拍时刻的转向率 */
    double elapsed;        /* 距上一次 RLS 拍的累计时间 (s)（自降频） */
    bool   first;
    bool   excited;
} nomoto_identifier_t;

/* 默认参数（对应原 C++ Params 的默认成员初始化值） */
static inline nomoto_identifier_params_t nomoto_identifier_default_params(void) {
    nomoto_identifier_params_t p;
    p.lambda   = 0.98;
    p.beat_sec = 1.0;
    p.delta_min = 3.0;
    p.r_min    = 0.5;
    p.dr_min   = 0.2;
    p.p0       = 1.0;
    p.d_scale  = 50.0;
    p.dr_scale = 1.0;
    return p;
}

static inline void nomoto_identifier_reset(nomoto_identifier_t* self) {
    self->theta[0] = 0.0;  /* K */
    self->theta[1] = 0.0;  /* T */
    self->P[0][0] = self->params.p0; self->P[0][1] = 0.0;
    self->P[1][0] = 0.0;             self->P[1][1] = self->params.p0;
    self->prev_r = 0.0;
    self->elapsed = 0.0;
    self->first = true;
    self->excited = false;
}

/* 参数合法性：λ∈(0,1]、beat_sec>0、归一化尺度 d_scale/dr_scale>0、p0>0、
 * 激励阈值≥0，且全部有限——非法值（如 λ=0 使 1/λ=inf、d_scale=0 使 φ=inf）
 * 会使 θ/P 在若干拍内退化为 NaN 且不可恢复。 */
static inline bool nomoto_identifier_validate_params_(const nomoto_identifier_params_t* p) {
    return p && isfinite(p->lambda) && p->lambda > 0.0 && p->lambda <= 1.0
        && isfinite(p->beat_sec) && p->beat_sec > 0.0
        && isfinite(p->delta_min) && p->delta_min >= 0.0
        && isfinite(p->r_min)    && p->r_min >= 0.0
        && isfinite(p->dr_min)   && p->dr_min >= 0.0
        && isfinite(p->p0)       && p->p0 > 0.0
        && isfinite(p->d_scale)  && p->d_scale > 0.0
        && isfinite(p->dr_scale) && p->dr_scale > 0.0;
}

/* 校验后按新参数 reset；非法参数拒绝并保留原配置与辨识状态。 */
static inline bool nomoto_identifier_try_set_params(nomoto_identifier_t* self,
                                                    const nomoto_identifier_params_t* p) {
    if (!nomoto_identifier_validate_params_(p)) return false;
    self->params = *p;
    nomoto_identifier_reset(self);
    return true;
}

/* 构造：默认参数（对应原默认构造函数） */
static inline void nomoto_identifier_init(nomoto_identifier_t* self) {
    self->params = nomoto_identifier_default_params();
    nomoto_identifier_reset(self);
}

/* 构造：指定参数（对应原 explicit NomotoIdentifier(const Params&)）。
 * 非法构造参数也必须留下完整、可用的默认辨识器。 */
static inline void nomoto_identifier_init_params(nomoto_identifier_t* self,
                                                 const nomoto_identifier_params_t* p) {
    nomoto_identifier_init(self);
    (void)nomoto_identifier_try_set_params(self, p);
}

/* 同 try_set_params 的 void 形式；调用方需获知成败时改用 try_set_params。 */
static inline void nomoto_identifier_set_params(nomoto_identifier_t* self,
                                                const nomoto_identifier_params_t* p) {
    (void)nomoto_identifier_try_set_params(self, p);
}

static inline const nomoto_identifier_params_t* nomoto_identifier_params(
        const nomoto_identifier_t* self) {
    return &self->params;
}

/* 暂停/时钟不可信时保留模型与协方差，恢复首个有效样本只播种时间锚。 */
static inline void nomoto_identifier_suspend(nomoto_identifier_t* self) {
    self->first = true;
    self->elapsed = 0.0;
    self->excited = false;
}

/* 输入：舵角 δ (deg)、转向率 r (deg/s)、距上次调用的真实间隔 dtNow (s)
 * 可以任意频率调用；内部累计满 beat_sec 才做一次 RLS 拍（点采样：取拍时刻的样本）
 * 输出：是否本拍 RLS 更新被接受（满足激励条件）；未到期/被拒一律 false */
static inline bool nomoto_identifier_update(nomoto_identifier_t* self,
                                            double delta, double r, double dtNow) {
    /* P6 整改：入口范围校验，超限丢弃该拍（不污染 θ）
     * P11 整改：被拒绝的拍不再写入 prev_r——否则 NaN/毛刺会成为下一拍差分锚点，
     *           dr=(r-prev_r)/Δt 被污染后经激励门控进入 φ，永久毒化 θ/P */
    if (!isfinite(dtNow) || dtNow <= 0.0 || !isfinite(self->elapsed + dtNow)) {
        nomoto_identifier_suspend(self);
        return false;
    }
    /* 坏测量仍经历真实时间，不能把缺失区间压缩成一个正常采样周期。 */
    self->elapsed += dtNow;
    if (!isfinite(delta) || !isfinite(r) || fabs(delta) > 35.0 || fabs(r) > 30.0) {
        self->excited = false;
        return false;
    }
    if (self->first) {
        self->prev_r = r;
        self->elapsed = 0.0;
        self->first = false;
        self->excited = false;
        return false;
    }

    /* 自降频：未满一个 RLS 拍间隔只累计时间，不做递推 */
    if (self->elapsed < self->params.beat_sec) return false;
    const double beatDt = self->elapsed;  /* 自测拍长（≈beat_sec，消除调用频率假设） */
    self->elapsed = 0.0;

    /* §3.10.3 激励条件：舵角足够大，且转向率或转向加速度足够大
     * （保留 r 过零附近的高 dr 瞬态，否则 T 欠定） */
    const double dr = (r - self->prev_r) / beatDt;
    self->excited = (fabs(delta) > self->params.delta_min &&
                     (fabs(r) > self->params.r_min || fabs(dr) > self->params.dr_min));
    if (!self->excited) {
        self->prev_r = r;
        return false;
    }

    /* φ = [δ/d_scale, -dr/dr_scale]（归一化，消除量级差导致的病态） */
    const double phi[2] = { delta / self->params.d_scale, -dr / self->params.dr_scale };

    /* 增益 K_k = P·φ / (λ + φᵀPφ) */
    double Pphi[2] = {
        self->P[0][0]*phi[0] + self->P[0][1]*phi[1],
        self->P[1][0]*phi[0] + self->P[1][1]*phi[1]
    };
    const double denom = self->params.lambda + phi[0]*Pphi[0] + phi[1]*Pphi[1];
    if (fabs(denom) < 1e-12) { self->prev_r = r; return false; }
    const double gainK[2] = { Pphi[0]/denom, Pphi[1]/denom };

    /* 残差 e = y - φᵀθ */
    const double y = r;
    const double yhat = phi[0]*self->theta[0] + phi[1]*self->theta[1];
    const double err = y - yhat;

    /* θ ← θ + K·e */
    self->theta[0] += gainK[0] * err;
    self->theta[1] += gainK[1] * err;

    /* P ← (1/λ)(P - K·φᵀ·P)，加 P-floor 防止协方差塌陷（保持长期自适应） */
    const double invL = 1.0 / self->params.lambda;
    const double pFloor = 1e-3;  /* 协方差下界 */
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            self->P[i][j] = invL * (self->P[i][j] - gainK[i]*Pphi[j]);
        }
    }
    /* 浮点下 P01/P10 独立递推存在 ulp 级舍入差：该反对称分量不受 φᵀPφ 压制，
     * 每拍被 1/λ 乘性放大（纯指数增长，约 10h 连续激励后 θ/P 突变 NaN）。
     * 每拍对称化消除该分量。 */
    self->P[0][1] = self->P[1][0] = 0.5 * (self->P[0][1] + self->P[1][0]);
    /* 对角元保底 */
    if (self->P[0][0] < pFloor) self->P[0][0] = pFloor;
    if (self->P[1][1] < pFloor) self->P[1][1] = pFloor;

    /* 自愈兜底：θ/P 一旦出现非有限值即回初始状态，
     * 后续首个有效样本重新播种时间锚。 */
    if (!isfinite(self->theta[0]) || !isfinite(self->theta[1]) ||
        !isfinite(self->P[0][0]) || !isfinite(self->P[0][1]) ||
        !isfinite(self->P[1][0]) || !isfinite(self->P[1][1])) {
        nomoto_identifier_reset(self);
        return false;
    }

    self->prev_r = r;
    return true;
}

/* 物理量：r = K·δ - T·dr = θ0·(δ/d_scale) + θ1·(-dr/dr_scale)
 *   → K = θ0 / d_scale, T = θ1 / dr_scale */
static inline double nomoto_identifier_get_k(const nomoto_identifier_t* self) {
    return self->theta[0] / self->params.d_scale;
}
static inline double nomoto_identifier_get_t(const nomoto_identifier_t* self) {
    return self->theta[1] / self->params.dr_scale;
}
static inline bool nomoto_identifier_excited(const nomoto_identifier_t* self) {
    return self->excited;
}

/* P6 整改：物理合理性检查，辨识结果应满足 K∈(0,2]、T∈[1,60]s */
static inline bool nomoto_identifier_valid(const nomoto_identifier_t* self) {
    const double kHat = nomoto_identifier_get_k(self);
    const double tHat = nomoto_identifier_get_t(self);  /* 用物理量（已反归一化） */
    return isfinite(kHat) && isfinite(tHat)
        && kHat > 0.0 && kHat <= 2.0
        && tHat >= 1.0 && tHat <= 60.0;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* NOMOTO_IDENTIFIER_H */
