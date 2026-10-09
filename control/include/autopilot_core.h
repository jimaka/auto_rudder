/* autopilot_core.h
 * 自动舵核心集成（对应文档 §5 定位与控制联合工作流）
 *   将 PD 控制器 + 增益调度 + 在线辨识 + 自动优化 + 机动序列 整合
 *   仅算法层，IO 由外部注入
 *   P12 整改：ESC 增益所有权与漂移重基线；振荡检测仅在航向参考稳定后喂入
 *            （R1 起这些编排逻辑已迁入 AutoTuner 内部，见 auto_tuner.h）
 *   P14 新增：自动 Z 形辨识试验（autopilot_core_start_identify_trial）——自动执行
 *            Z 形机动，期间喂辨识器，机动收官经 auto_tuner_establish_baseline 应用增益
 *   R1 深化：自动优化的编排（节拍/窗口/增益所有权/稳定门/回退/重锚）全部收进
 *            auto_tuner_tick()；本模块回归本职——模式状态机 + 机动编排 + 每拍转发。
 *            辨识器自降频（任意频率喂），core 不再维护任何调参计数器/增益副本。
 * C99 header-only：全部函数为 static inline
 */
#ifndef AUTOPILOT_CORE_H
#define AUTOPILOT_CORE_H

#include "pd_controller.h"
#include "gain_schedule.h"
#include "nomoto_identifier.h"
#include "auto_tuner.h"
#include "maneuver_sequencer.h"
#include "param_store.h"
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 传感器输入（原 struct SensorInput，字段名保持原样） */
typedef struct {
    double headingDeg;     /* AHRS 艏向 */
    double rateDegS;       /* AHRS 转向率 */
    double rudderDeg;      /* 舵角反馈 */
    double speedKn;        /* 船速 */
    int    seaState;       /* 海况 0..3 */
} sensor_input_t;

/* 自动舵模式（原 enum class Mode） */
typedef enum {
    AP_MODE_MANUAL = 0,
    AP_MODE_AUTO_HEADING,
    AP_MODE_AUTO_MANEUVER,
    AP_MODE_HOLD
} ap_mode_t;

/* P14：自动 Z 形辨识试验状态（§3.9.4 Z 形试验辨识的自动化）
 * （原 enum class IdentTrialState） */
typedef enum {
    IDENT_TRIAL_NONE = 0,
    IDENT_TRIAL_RUNNING,
    IDENT_TRIAL_OK,
    IDENT_TRIAL_FAILED
} ident_trial_state_t;

/* 自动舵核心（原 class AutopilotCore） */
typedef struct {
    pd_controller_t       pd_;
    gain_schedule_t       schedule_;
    nomoto_identifier_t   identifier_;
    auto_tuner_t          tuner_;
    maneuver_sequencer_t  sequencer_;
    ap_mode_t             mode_;
    double                heading_ref_;
    bool                  pending_baseline_;  /* P11: 首拍以实际舵角初始化舵速基准 */
    double                hold_rudder_;       /* P9: HOLD 模式冻结舵角 */
    double                last_rudder_cmd_;   /* P9: 上一拍舵角指令 */
    ident_trial_state_t   ident_trial_;       /* P14: Z 形辨识试验状态 */
} autopilot_core_t;

/* 原默认构造：各子模块默认初始化，mode=MANUAL */
static inline void autopilot_core_init(autopilot_core_t* self) {
    pd_controller_init(&self->pd_);
    gain_schedule_init(&self->schedule_);
    nomoto_identifier_init(&self->identifier_);
    auto_tuner_init(&self->tuner_);
    maneuver_sequencer_init(&self->sequencer_);
    self->mode_              = AP_MODE_MANUAL;
    self->heading_ref_       = 0.0;
    self->pending_baseline_  = false;
    self->hold_rudder_       = 0.0;
    self->last_rudder_cmd_   = 0.0;
    self->ident_trial_       = IDENT_TRIAL_NONE;
}

/* AUTO_HEADING 每拍闭环（P11 整改：从 step() 抽取，供机动完成拍复用）
 * R1 深化：自动优化编排全部收进 auto_tuner_tick()，本函数只剩
 *          调度查询 → 喂辨识器 → tick → 转发增益 → PD 闭环
 * （内部函数，原 private 方法 headingControlStep） */
static inline double autopilot_core_heading_control_step_(autopilot_core_t* self,
                                                          const sensor_input_t* s,
                                                          double dt) {
    double Kp, Kd;
    tuner_input_t in;
    gain_command_t g;

    /* P11 整改：切入 AUTO_HEADING 的首拍以实际舵角作为舵速限幅基准 */
    if (self->pending_baseline_) {
        self->pending_baseline_ = false;
        pd_controller_init_baseline(&self->pd_, s->rudderDeg);
    }

    /* §3.6 增益调度 */
    gain_schedule_query(&self->schedule_, s->speedKn, s->seaState, &Kp, &Kd);

    /* 辨识器自降频（R1）：任意频率喂，内部满 1 s 才做 RLS 拍 */
    nomoto_identifier_update(&self->identifier_, s->rudderDeg, s->rateDegS, dt);

    /* §3.10 自动优化（R1：速度门控/辨识评估/ESC/稳定门/回退/扰动全部内收） */
    in.headingRefDeg = self->heading_ref_;
    in.headingDeg    = s->headingDeg;
    in.rudderDeg     = s->rudderDeg;
    in.speedKn       = s->speedKn;
    in.dt            = dt;
    in.schedKp       = Kp;
    in.schedKd       = Kd;
    {
        /* 辨识器当前估计的快照（辨识器保持独立模块，经快照传入调参器）
         * （内部函数，原 private 方法 idSnapshot） */
        id_snapshot_t snap;
        snap.excited = nomoto_identifier_excited(&self->identifier_);
        snap.valid   = nomoto_identifier_valid(&self->identifier_);
        snap.K       = nomoto_identifier_get_k(&self->identifier_);
        snap.T       = nomoto_identifier_get_t(&self->identifier_);
        in.id        = snap;
    }
    g = auto_tuner_tick(&self->tuner_, &in);

    /* P1 整改：用 set_gains/set_dt 替代 set_params，避免每周期 reset 清空状态 */
    pd_controller_set_dt(&self->pd_, dt);
    pd_controller_set_gains(&self->pd_, g.Kp, g.Kd);
    return pd_controller_update(&self->pd_, self->heading_ref_, s->headingDeg);
}

/* P14：Z 形辨识试验收官——辨识结果物理合理且极点配置/稳定检查通过，
 *       才把新增益设为基线并应用（ESC 从该基线继续微调）；否则保持原增益。
 *       R1：评估路径收进 auto_tuner_establish_baseline（机动刚结束振荡测量无效，
 *       osc 条件以 0 传入由 ζ/ωn 代数条件把关，与 P12 参考机动期间同一理由）。
 * （内部函数，原 private 方法 finalizeIdentTrial） */
static inline void autopilot_core_finalize_ident_trial_(autopilot_core_t* self) {
    id_snapshot_t snap;
    bool ok;
    snap.excited = nomoto_identifier_excited(&self->identifier_);
    snap.valid   = nomoto_identifier_valid(&self->identifier_);
    snap.K       = nomoto_identifier_get_k(&self->identifier_);
    snap.T       = nomoto_identifier_get_t(&self->identifier_);
    ok = auto_tuner_establish_baseline(&self->tuner_, &snap);
    self->ident_trial_ = ok ? IDENT_TRIAL_OK : IDENT_TRIAL_FAILED;
}

/* P9 整改：set_mode 做状态清理，避免跨模式状态污染 */
static inline void autopilot_core_set_mode(autopilot_core_t* self, ap_mode_t m) {
    if (m == self->mode_) return;
    /* 切入新模式前清理上一模式的残留状态 */
    pd_controller_reset(&self->pd_);
    self->ident_trial_ = IDENT_TRIAL_NONE;  /* P14：切模式取消进行中的辨识试验 */
    /* 切出 AUTO_HEADING/AUTO_MANEUVER 时挂起自动优化（R1：suspend 清测量状态、留基线） */
    if (m == AP_MODE_MANUAL || m == AP_MODE_HOLD) auto_tuner_suspend(&self->tuner_);
    /* HOLD 模式：冻结当前舵角作为保持指令 */
    if (m == AP_MODE_HOLD) {
        self->hold_rudder_ = pd_controller_params(&self->pd_)->dt > 0 ? self->last_rudder_cmd_ : 0.0;
    }
    /* P11 整改：切入 AUTO_HEADING 时，首拍以实际舵角初始化舵速限幅基准，
     *           避免舵令从 0° 爬升（真实舵面并不在 0°） */
    if (m == AP_MODE_AUTO_HEADING) self->pending_baseline_ = true;
    self->mode_ = m;
}

static inline ap_mode_t autopilot_core_mode(const autopilot_core_t* self) {
    return self->mode_;
}

/* 设置航向保持目标 */
static inline void autopilot_core_set_heading_ref(autopilot_core_t* self, double ref) {
    self->heading_ref_ = ref;
}

/* 启动机动 */
static inline void autopilot_core_start_maneuver(autopilot_core_t* self,
                                                 const maneuver_leg_t* legs, size_t n) {
    self->ident_trial_ = IDENT_TRIAL_NONE;  /* P14：普通机动抢占进行中的辨识试验 */
    maneuver_sequencer_set_legs(&self->sequencer_, legs, n);
    self->mode_ = AP_MODE_AUTO_MANEUVER;
}

/* P14：自动 Z 形辨识试验——执行 dz/phiz 的 Z 形机动，期间喂辨识器（自降频）；
 *       机动结束自动 极点配置 → 稳定性检查 → 应用新增益（auto_tuner_establish_baseline），
 *       结果经 autopilot_core_ident_trial_state()/autopilot_core_identifier()/
 *       autopilot_core_pd() 读取
 * C 无默认实参，原默认值 dz=20.0, phiz=20.0, cycles=4 需调用方显式给出 */
static inline void autopilot_core_start_identify_trial(autopilot_core_t* self,
                                                       double dz, double phiz, int cycles) {
    maneuver_leg_t legs[MANEUVER_SEQUENCER_MAX_LEGS];
    const size_t n = maneuver_sequencer_zigzag(legs, MANEUVER_SEQUENCER_MAX_LEGS,
                                               0.0, dz, phiz, cycles, false);
    nomoto_identifier_reset(&self->identifier_);   /* 重新辨识，不被历史数据污染 */
    maneuver_sequencer_set_legs(&self->sequencer_, legs, n);
    self->ident_trial_ = IDENT_TRIAL_RUNNING;
    self->mode_ = AP_MODE_AUTO_MANEUVER;
}

static inline ident_trial_state_t autopilot_core_ident_trial_state(const autopilot_core_t* self) {
    return self->ident_trial_;
}

/* 主循环：50 Hz 调用
 * 输出：目标舵角 (deg) */
static inline double autopilot_core_step(autopilot_core_t* self,
                                         const sensor_input_t* s, double dt) {
    double rudder_cmd = 0.0;

    switch (self->mode_) {
        case AP_MODE_MANUAL:
            rudder_cmd = s->rudderDeg;  /* 透传 */
            break;

        case AP_MODE_AUTO_HEADING:
            rudder_cmd = autopilot_core_heading_control_step_(self, s, dt);
            break;

        case AP_MODE_AUTO_MANEUVER: {
            maneuver_sequencer_cmd_t cmd =
                maneuver_sequencer_update(&self->sequencer_, s->headingDeg, s->rateDegS, dt);
            if (maneuver_sequencer_done(&self->sequencer_)) {
                /* P14：Z 形辨识试验收官——辨识有效则 极点配置+应用，失败保持原增益 */
                if (self->ident_trial_ == IDENT_TRIAL_RUNNING)
                    autopilot_core_finalize_ident_trial_(self);
                /* P11 整改：完成拍不再输出 0（那是绕过舵速限幅的瞬时跳变），
                 *           立即转入航向保持并闭环运行本拍 */
                self->mode_ = AP_MODE_AUTO_HEADING;
                self->heading_ref_ = s->headingDeg;  /* 保持当前航向 */
                rudder_cmd = autopilot_core_heading_control_step_(self, s, dt);
                break;
            }
            /* P14：辨识试验期间喂辨识器（自降频，任意频率调用均正确；
             *       试验显式发起，不受调参器速度门控影响） */
            if (self->ident_trial_ == IDENT_TRIAL_RUNNING) {
                nomoto_identifier_update(&self->identifier_, s->rudderDeg, s->rateDegS, dt);
            }
            if (cmd.is_heading) {
                double Kp, Kd;
                self->heading_ref_ = cmd.heading;
                /* P13 整改：机动 HEADING 段补齐增益调度查询（否则全程停留默认增益，
                 *           慢船直航段目标航向丢失）；辨识/ESC 在机动中仍保持挂起。 */
                gain_schedule_query(&self->schedule_, s->speedKn, s->seaState, &Kp, &Kd);
                pd_controller_set_gains(&self->pd_, Kp, Kd);
                /* P1 整改：用 set_dt 替代 set_params，避免切段 reset 清状态 */
                pd_controller_set_dt(&self->pd_, dt);
                rudder_cmd = pd_controller_update(&self->pd_, self->heading_ref_, s->headingDeg);
            } else {
                /* P7 整改：RUDDER 段经 PD 的 saturate() 施加幅值/舵速限幅 */
                pd_controller_set_dt(&self->pd_, dt);
                rudder_cmd = pd_controller_saturate(&self->pd_, cmd.rudder);
            }
            break;
        }

        case AP_MODE_HOLD:
            /* P9 整改：HOLD 保持上一拍舵角指令（冻结），而非输出 0 */
            rudder_cmd = self->hold_rudder_;
            break;
    }
    self->last_rudder_cmd_ = rudder_cmd;  /* P9: 记录用于 HOLD 冻结 */
    return rudder_cmd;
}

static inline const pd_controller_t* autopilot_core_pd(const autopilot_core_t* self) {
    return &self->pd_;
}

static inline const nomoto_identifier_t* autopilot_core_identifier(const autopilot_core_t* self) {
    return &self->identifier_;
}

static inline const auto_tuner_t* autopilot_core_tuner(const autopilot_core_t* self) {
    return &self->tuner_;
}

static inline const maneuver_sequencer_t* autopilot_core_sequencer(const autopilot_core_t* self) {
    return &self->sequencer_;
}

/* 仿真/标定场景注入自定义调度表（开发文档 §4.4） */
static inline gain_schedule_t* autopilot_core_schedule_mut(autopilot_core_t* self) {
    return &self->schedule_;
}

/* R1：调参器参数注入收窄为整组设置（替代暴露 mutable 引用的 tunerMut 后门） */
static inline void autopilot_core_set_tuner_params(autopilot_core_t* self,
                                                   const auto_tuner_params_t* p) {
    auto_tuner_set_params(&self->tuner_, p);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* AUTOPILOT_CORE_H */
