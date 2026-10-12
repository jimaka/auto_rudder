# C 语言移植修改记录

> **分支**：feat/c-port
> **基线**：feat/tuner-debug-interface 分支 HEAD
> **移植范围**：control/ 目录（算法库 + 仿真器 + 调试 CLI）
> **编制日期**：2026-10-09
> **代码目录**：`control/include/`、`control/sim/`、`control/tools/`

---

## 目录

1. [背景与目标](#1-背景与目标)
2. [移植范围](#2-移植范围)
3. [移植约定](#3-移植约定)
4. [API 对照表](#4-api-对照表)
5. [构建系统变更](#5-构建系统变更)
6. [集成期修复](#6-集成期修复)
7. [验证结果](#7-验证结果)
8. [已知差异与使用注意](#8-已知差异与使用注意)
9. [遗留事项](#9-遗留事项)

---

## 1. 背景与目标

`control/` 原为一套由 9 个 header-only C++17 模块组成的船舶自动舵控制算法库，目标平台包含仅保证 C 工具链的 ECU 嵌入式环境。本分支将算法库连同闭环仿真器与实船调试 CLI **完整移植为 C99**，移植全程以**行为零变化**为硬约束：不改算法、不调常量、不改输出格式，仅做语言层面的等价改写。

| 项 | 移植前 | 移植后 |
|----|--------|--------|
| 算法库 | 9 个 `.hpp`，C++17 header-only | 9 个 `.h`，C99 header-only（全部 `static inline`） |
| 仿真器 | 4 个 `.hpp` + `main.cpp`（C++17） | 4 个 `.h` + `main.c`（C99） |
| 调试 CLI | `tools/tuner_debug_cli.cpp` | `tools/tuner_debug_cli.c` |
| 单元测试 | 9 个 gtest 测试（C++17） | 仍为 C++17，经 `extern "C"` 包含 C 头，作为 C API 的验证安全网 |

## 2. 移植范围

### 2.1 移植清单

| 目录 | 内容 | 说明 |
|------|------|------|
| `control/include/` | 9 个头文件：angle_utils、pd_controller、gain_schedule、nomoto_identifier、maneuver_sequencer、param_store、auto_tuner、autopilot_core、tuner_debug_api | 算法库主体，header-only 架构保留 |
| `control/sim/` | nomoto_plant、disturbances、scenarios、simulator 四个头文件 + `main.c` | 50 Hz 闭环仿真 runner 与场景矩阵 |
| `control/tools/` | `tuner_debug_cli.c` | 实船调试命令行（ar_tuner_debug） |

### 2.2 不移植清单（有意保留）

| 目录/文件 | 保留原因 |
|-----------|----------|
| `control/tests/` 9 个 gtest 测试 | 仍为 C++17，作为 C API 的验证安全网；经 `extern "C"` 直接包含 C 头文件，调用面适配后语义不变 |
| `control/tools/` Python 工具（plot_sim.py、esc_monitor.py、tuner_debug_monitor.py、tuner_debug_accept.py 等） | 与实现语言无关，不涉及 |
| `control/ui/`（HTML/JS 可视化） | 与实现语言无关，不涉及 |
| `docs/` 及 `control/*.md` 设计文档 | 此次不同步，见 §9 遗留事项 |

### 2.3 逐文件对照表

行数为实测值：旧文件取自基线 HEAD（`git show HEAD:<路径>`），新文件取工作区（`wc -l`）。

| 旧文件（C++） | 旧行数 | 新文件（C99） | 新行数 | 要点备注 |
|---------------|-------:|---------------|-------:|----------|
| include/angle_utils.hpp | 36 | include/angle_utils.h | 44 | 自由函数加 `ar_` 前缀；`M_PI` 改为 `AR_PI` 宏 |
| include/pd_controller.hpp | 127 | include/pd_controller.h | 186 | `Params` NSDMI 改为 `pd_controller_default_params()`；`kMinDt/kMinQuant` 改宏 |
| include/gain_schedule.hpp | 85 | include/gain_schedule.h | 117 | `std::vector` 改定长数组 + count（容量宏 32） |
| include/nomoto_identifier.hpp | 136 | include/nomoto_identifier.h | 189 | `K()/T()` 改名 `get_k/get_t`（避免与 `_t` typedef 冲突，见 §4.4） |
| include/maneuver_sequencer.hpp | 233 | include/maneuver_sequencer.h | 345 | 嵌套 `Leg/Cmd` 提升为顶层类型；预置工厂改输出数组 + 容量写法 |
| include/param_store.hpp | 207 | include/param_store.h | 265 | `std::function` 改函数指针 + `void* user`；调度表改定长数组 |
| include/auto_tuner.hpp | 513 | include/auto_tuner.h | 643 | 模板 `RingBuffer<double,3000>` 具体化；`OscillationDetector` 提升 |
| include/autopilot_core.hpp | 202 | include/autopilot_core.h | 298 | 枚举加 `AP_MODE_*`/`IDENT_TRIAL_*` 前缀；`startIdentifyTrial` 默认实参取消 |
| include/tuner_debug_api.hpp | 170 | include/tuner_debug_api.h | 244 | `friend` 直访改为直读公开结构体字段 |
| 小计（算法库） | 1709 | 小计（算法库） | 2331 | |
| sim/nomoto_plant.hpp | 46 | sim/nomoto_plant.h | 77 | 公开字段保持原名，运行状态改 `r_/psi_/delta_act_` |
| sim/disturbances.hpp | 56 | sim/disturbances.h | 83 | LCG 引用传种子改指针；`M_PI` 改 `AR_PI` |
| sim/scenarios.hpp | 67 | sim/scenarios.h | 98 | `std::string name` 改 `char name[32]`；工厂函数改输出数组写法 |
| sim/simulator.hpp | 803 | sim/simulator.h | 1151 | `std::vector` 结果改 malloc/realloc 动态数组，配套 `*_free` |
| sim/main.cpp | 359 | sim/main.c | 426 | CLI 参数解析改 `strcmp` 分派 |
| 小计（仿真器） | 1331 | 小计（仿真器） | 1835 | |
| tools/tuner_debug_cli.cpp | 309 | tools/tuner_debug_cli.c | 348 | `istringstream` 解析改空白分词 + `strtod`；`getline` 改 `fgets` |
| **合计** | **3349** | **合计** | **4514** | 净增 1165 行（+34.8%） |

行数增长的主要来源：各头部的"C 移植说明"注释、`extern "C"` 与 include guard 样板、替代 NSDMI/构造函数的显式初始化函数、动态数组管理与释放函数。算法语句本身逐行对应，未重写。

### 2.4 测试适配

`control/tests/` 9 个 gtest 文件仅做调用面适配（包含 `.h`、命名空间 `ar::` 移除、方法调用改函数调用、默认实参显式化），语言标准与断言内容不变；`control/tests/CMakeLists.txt` 未改动。

## 3. 移植约定

以下为本分支统一规则，后续维护与新增模块必须遵守。

| 约定 | C++ 原写法 | C 移植写法 |
|------|-----------|-----------|
| header-only 架构 | `.hpp`，`#pragma once` 或 guard | `.h`，全部函数 `static inline`；include guard + `extern "C"` 保护（供 C++ 测试直接包含） |
| 命名空间 | `namespace ar`（仿真层 `ar::sim`） | 取消；自由函数加 `ar_` 前缀，仿真层函数加模块前缀 |
| 类型 | `class Xxx` / 嵌套 `struct` | `xxx_t` typedef 结构体 |
| 方法 | `obj.method(args)` | `<模块前缀>_<snake_case>(&obj, args)`，`self` 恒为首参 |
| const 方法 | `method() const` | `const xxx_t* self` 首参 |
| 构造与默认值 | 构造函数 + NSDMI + 默认实参 | `<前缀>_init(self)` / `<前缀>_init_params(self, &p)`；默认参数由 `<前缀>_default_params(void)` 按值返回；C 无默认实参，调用处显式传值 |
| 引用出参 | `void f(double& Kp, double& Kd)` | 指针出参 `f(..., double* kp, double* kd)`；小结果结构可按值返回 |
| 公开小 POD 字段 | `Kp`、`Kd`、`escAmp` 等 | 字段名保持原样，调用方代码无需改名 |
| 内部状态 | `prevErr_`、`curKp_` 等 | snake_case 并保留尾随下划线（`prev_err_`、`cur_kp_`），视为模块内部，使用方不得依赖 |
| 私有机制 | `private:` 方法/成员 | 全部导出，函数名加尾随下划线（如 `pd_controller_quantize_`）并在注释标注"内部" |
| 模板 | `RingBuffer<double, 3000>` | 具体化为 `auto_tuner_ring_buffer_t`，容量由宏固定 |
| `std::vector`（定长可界） | 增益调度表、机动航段、存储调度表 | 内嵌定长数组 + `count`，容量宏均为 32，超出截断 |
| `std::vector`（变长结果） | simulator 的 samples/settles | malloc/realloc 动态数组（指针 + count + cap 三件套），配套 `*_free` 释放函数 |
| `std::string` | 场景名、路径 | `char name[32]` 定长数组 / `const char*` |
| `std::function` | param_store 的 IO/时钟回调 | 函数指针 typedef + 单一 `void* user` 上下文 |
| 嵌套类 | `AutoTuner::OscillationDetector`、`Xxx::Params` | 提升为顶层 `oscillation_detector_t`、各模块 `*_params_t` |
| `friend` 直访 | `TunerDebugApi` 为 `AutoTuner` 友元 | C 结构体天然公开，`tuner_debug_api.h` 直读 `auto_tuner_t` 字段，与原 friend 语义等价 |

`constexpr` 全部改为宏，主要宏如下（数值逐字保持）：

| 宏 | 数值 | 原 C++ 出处 |
|----|------|-------------|
| `AR_PI` / `AR_DEG2RAD` / `AR_RAD2DEG` | π 及角度换算 | 手写常量 / `M_PI` |
| `PD_CONTROLLER_MIN_DT` / `PD_CONTROLLER_MIN_QUANT` | 1e-3 / 1e-3 | `PdController::kMinDt/kMinQuant` |
| `AUTO_TUNER_WIN_N` | 3000 | `RingBuffer<double, 3000>` 模板实参（60 s / 0.02 s） |
| `AUTO_TUNER_REBASELINE_TOL` | 0.25 | `AutoTuner::kReBaselineTol`（K/T 漂移重基线阈值） |
| `AUTO_TUNER_REBASELINE_K_FLOOR` / `AUTO_TUNER_REBASELINE_T_FLOOR` | 0.05 / 1.0 | 相对漂移分母下限 |
| `AUTO_TUNER_OSC_REF_SETTLE_SEC` | 30.0 | `kOscRefSettleSec`（参考稳定后振荡检测才喂入） |
| `GAIN_SCHEDULE_MAX_POINTS` | 32 | 默认调度表 14 项的 2 倍以上 |
| `MANEUVER_SEQUENCER_MAX_LEGS` | 32 | 预置序列最大需求 12 段的 2 倍以上 |
| `PARAM_STORE_MAX_SCHED_POINTS` | 32 | 存储调度表行数上限 |
| `PARAM_STORE_MAX_PAYLOAD_SIZE` / `PARAM_STORE_LOAD_BUF_SIZE` | 按区块计算 / 4096 | 序列化缓冲上限（与原实现一致） |

## 4. API 对照表

按模块列出 C++ 旧接口到 C 新接口的代表性映射；完整接口以各头文件为准。

### 4.1 angle_utils

| C++（ar::） | C | 备注 |
|-------------|---|------|
| `normalizeAngleRad(a)` | `ar_normalize_angle_rad(a)` | 自由函数统一 `ar_` 前缀 |
| `normalizeAngleDeg(a)` | `ar_normalize_angle_deg(a)` | |
| `angleDiffRad(ref, act)` | `ar_angle_diff_rad(ref, act)` | |
| `angleDiffDeg(ref, act)` | `ar_angle_diff_deg(ref, act)` | |

### 4.2 pd_controller

| C++ | C | 备注 |
|-----|---|------|
| `PdController` | `pd_controller_t` | |
| `PdController::Params` | `pd_controller_params_t` | 字段名保持 Kp/Kd/dMax/ddMax/deadzone/tau/quant/dt |
| `PdController()` / `PdController(p)` | `pd_controller_init(&c)` / `pd_controller_init_params(&c, &p)` | 默认值由 `pd_controller_default_params()` 按值返回 |
| `setParams(p)` / `params()` | `pd_controller_set_params(&c, &p)` / `pd_controller_params(&c)` | 后者返回 const 指针 |
| `update(ref, act)` | `pd_controller_update(&c, ref, act)` | |
| `saturate(v)` | `pd_controller_saturate(&c, v)` | |
| `setGains` / `setDt` / `initBaseline` / `reset` | `pd_controller_set_gains` / `set_dt` / `init_baseline` / `reset` | |
| private `quantize(v)` | `pd_controller_quantize_(&c, v)` | 内部函数，尾随下划线 |
| `kMinDt` / `kMinQuant` | `PD_CONTROLLER_MIN_DT` / `PD_CONTROLLER_MIN_QUANT` | constexpr 改宏 |

### 4.3 gain_schedule

| C++ | C | 备注 |
|-----|---|------|
| `GainPoint` | `gain_point_t` | 字段按 C 惯例改 snake_case（speed_min/sea_state/kp/kd） |
| `GainSchedule` | `gain_schedule_t` | 内嵌 `table[32]` + `count` |
| 默认构造（填默认表） | `gain_schedule_init(&g)` | |
| `query(speed, sea, Kp&, Kd&)` | `gain_schedule_query(&g, speed, sea, &kp, &kd)` | 引用出参改指针 |
| `table()` | `gain_schedule_table(&g)` + `gain_schedule_table_count(&g)` | |
| `setTable(vector)` | `gain_schedule_set_table(&g, pts, n)` | 非法表（含超出 32 项）拒绝并返回 false，保留旧表 |

### 4.4 nomoto_identifier

| C++ | C | 备注 |
|-----|---|------|
| `NomotoIdentifier` | `nomoto_identifier_t` | |
| `NomotoIdentifier::Params` | `nomoto_identifier_params_t` | 字段改 snake_case（beat_sec/delta_min/d_scale 等） |
| `NomotoIdentifier(p)` | `nomoto_identifier_init_params(&id, &p)` | 默认值由 `nomoto_identifier_default_params()` 返回 |
| `update(delta, r, dtNow)` | `nomoto_identifier_update(&id, delta, r, dt_now)` | |
| `K()` | `nomoto_identifier_get_k(&id)` | **非机械命名**：`K()/T()` 直译会与 `_t` typedef 冲突 |
| `T()` | `nomoto_identifier_get_t(&id)` | 对称起见 `K()` 同步改名 |
| `excited()` / `valid()` / `reset()` | `nomoto_identifier_excited` / `valid` / `reset` | |

### 4.5 maneuver_sequencer

| C++ | C | 备注 |
|-----|---|------|
| `Leg` / `Leg::Mode` / `Leg::Trigger` | `maneuver_leg_t` / `maneuver_leg_mode_t` / `maneuver_leg_trigger_t` | 枚举值加 `MANEUVER_LEG_MODE_*` 等前缀；`Leg()` 默认值改 `maneuver_leg_default()` |
| `ManeuverSequencer` / `ManeuverSequencer::Cmd` | `maneuver_sequencer_t` / `maneuver_sequencer_cmd_t` | |
| `setLegs(vector<Leg>)` | `maneuver_sequencer_set_legs(&s, legs, n)` | 容量 32，超出截断 |
| `update(heading, rate, dt)` | `maneuver_sequencer_update(&s, heading, rate, dt)` | 按值返回 `maneuver_sequencer_cmd_t` |
| `done()` / `currentIndex()` / `legs()` | `maneuver_sequencer_done` / `current_index` / `legs` + `leg_count` | |
| 静态 `ManeuverSequencer::zigzag(psi0, dz=10, phiz=10, N=5, ret=false)` | `maneuver_sequencer_zigzag(out, cap, psi0, dz, phiz, n, ret)` | **非机械签名**：工厂改向调用方输出数组写入，返回实际段数，全部参数显式传入 |
| 静态 `williamson/uTurn/circles/cloverleaf/search` | `maneuver_sequencer_williamson/u_turn/circles/cloverleaf/search` | 同上 `(out, cap, ...)` 约定 |

### 4.6 param_store

| C++ | C | 备注 |
|-----|---|------|
| 自由 `crc32` / LE 读写 helper | `param_store_crc32` / `param_store_write_le_u32` 等 | |
| `ControlParams` | `control_params_t` | 字段改 snake_case（rudder_zero/k/t/kp/kd）；`schedTable` 改内嵌数组 + `sched_table_count` |
| NSDMI 默认值 | `control_params_default_params()` / `control_params_init(&p)` | |
| `serialize()` 返回 vector | `control_params_serialize(&p, buf, cap)` 返回长度 | |
| `deserialize(buf,len)` / `deserializeFrom` | `control_params_deserialize` / `control_params_deserialize_from` | |
| `updateCrc` / `verifyCrc` / `validateRange` | `control_params_update_crc` / `verify_crc` / `validate_range` | |
| `ParamStore(read, write, clock)`（std::function） | `param_store_init(&s, read_fn, write_fn, clock_fn, user)` | 三个回调 typedef（`param_store_read_fn` 等）共用一个 `void* user` |
| `save(p)` / `load(p)` | `param_store_save(&s, &p)` / `param_store_load(&s, &p)` | |

### 4.7 auto_tuner

| C++ | C | 备注 |
|-----|---|------|
| `AutoTuner` | `auto_tuner_t` | |
| `AutoTuner::Params` | `auto_tuner_params_t` | 字段名保持 zeta/wn/escAmp/escFreq/wU/wDu 等 |
| `IdSnapshot` / `TunerInput` / `GainCommand` | `id_snapshot_t` / `tuner_input_t` / `gain_command_t` | 字段名保持 |
| `RingBuffer<double, 3000>` | `auto_tuner_ring_buffer_t` + `clear/push/size/at` | 容量宏 `AUTO_TUNER_WIN_N` |
| `AutoTuner::OscillationDetector` | `oscillation_detector_t` + `init/reset/update/amplitude` | 嵌套类提升 |
| `AutoTuner()` / `AutoTuner(p)` | `auto_tuner_init(&t)` / `auto_tuner_init_params(&t, &p)` | 默认值由 `auto_tuner_default_params()` 返回 |
| `tick(TunerInput)` | `auto_tuner_tick(&t, &in)` | 按值返回 `gain_command_t` |
| `currentGains(Kp&, Kd&)` | `auto_tuner_current_gains(&t)` | 引用出参改按值返回 `gain_command_t` |
| 静态 `polePlacement(K, T, zeta, wn, Kp&, Kd&)` | `auto_tuner_pole_placement(K, T, zeta, wn, &kp, &kd)` | 静态方法直接落为模块函数 |
| `establishBaseline(snap)` / `suspend()` | `auto_tuner_establish_baseline(&t, &snap)` / `auto_tuner_suspend(&t)` | |
| `setBaseline` / `revert(Kp&,Kd&)` / `rebaseEsc` | `auto_tuner_set_baseline` / `auto_tuner_revert(&t, &kp, &kd)` / `auto_tuner_rebase_esc` | |
| 类内 `constexpr kReBaseline*` 等 | `AUTO_TUNER_REBASELINE_*` 等宏 | 见 §3 宏表 |

### 4.8 autopilot_core

| C++ | C | 备注 |
|-----|---|------|
| `SensorInput` | `sensor_input_t` | 字段名保持 headingDeg/rateDegS 等 |
| `Mode` / `IdentTrialState` | `ap_mode_t`（`AP_MODE_*`）/ `ident_trial_state_t`（`IDENT_TRIAL_*`） | enum class 改前缀枚举 |
| `AutopilotCore` | `autopilot_core_t` + `autopilot_core_init(&c)` | 成员即各子模块结构体 |
| `setMode` / `mode` / `setHeadingRef` / `startManeuver` | `autopilot_core_set_mode` / `mode` / `set_heading_ref` / `start_maneuver` | |
| `startIdentifyTrial(dz=20, phiz=20, cycles=4)` | `autopilot_core_start_identify_trial(&c, dz, phiz, cycles)` | C 无默认实参，调用处显式传 20/20/4 |
| `step(sensor, dt)` | `autopilot_core_step(&c, &s, dt)` | |
| `pd()` / `identifier()` / `tuner()` / `sequencer()` | `autopilot_core_pd` / `identifier` / `tuner` / `sequencer` | 返回 const 指针 |
| `scheduleMut()` / `setTunerParams(p)` | `autopilot_core_schedule_mut` / `set_tuner_params` | |
| private `headingControlStep` / `finalizeIdentTrial` | `autopilot_core_heading_control_step_` / `autopilot_core_finalize_ident_trial_` | 内部函数，尾随下划线 |

### 4.9 tuner_debug_api

| C++ | C | 备注 |
|-----|---|------|
| `TunerDebugApi(AutoTuner& t)` | `tuner_debug_api_init(&api, &tuner)` | 成员引用改指针 |
| `TunerDebugApi::Snapshot` | `tuner_debug_snapshot_t` | 字段名保持 |
| 静态 `snapshotOf(tuner)` | `tuner_debug_api_snapshot_of(&tuner)` | 直读 `auto_tuner_t` 字段 |
| `snapshot()` / `currentJ()` / `oscAmplitude()` | `tuner_debug_api_snapshot` / `current_j` / `osc_amplitude` | |
| `polePlacement` / `stabilityCheck` / `establishBaseline` / `evaluateEstimate` | `tuner_debug_api_pole_placement` / `stability_check` / `establish_baseline` / `evaluate_estimate` | |
| `ditherOnce` / `accumulateOnce` / `escStepOnce` / `settleWindowOnce` | `tuner_debug_api_dither_once` / `accumulate_once` / `esc_step_once` / `settle_window_once` | |
| `clampUpdate` / `oscFeed` / `oscReset` / `revertToBaseline` / `rebaseEsc` | `tuner_debug_api_clamp_update` / `osc_feed` / `osc_reset` / `revert_to_baseline` / `rebase_esc` | |
| `tick` / `suspend` / `reset` / `params` / `setParams` / `forceGains` | `tuner_debug_api_tick` / `suspend` / `reset` / `params` / `set_params` / `force_gains` | |
| `friend class TunerDebugApi` | 取消，直读公开字段 | 与原 friend 语义等价 |

### 4.10 sim 层（nomoto_plant / disturbances / scenarios / simulator）

| C++（ar::sim::） | C | 备注 |
|------------------|---|------|
| `NomotoPlant` | `nomoto_plant_t` + `nomoto_plant_init(&p, K, T)` | 公开字段 K/T/tauS/ddotMax/dMax 保持原名；运行状态改 `r_/psi_/delta_act_` |
| `plant.step(cmd, dt, disturb)` | `nomoto_plant_step_disturb(&p, cmd, dt, disturb)` / `nomoto_plant_step(&p, cmd, dt)` | 默认实参 `disturb=0` 拆为两个函数 |
| `Disturbances` | `disturbances_t` + `disturbances_init(&d)` | 公开字段保持原名 |
| `lcg(seed&)` | `disturbances_lcg(&seed)` | 引用改指针 |
| `seaFactor/setSeaState/disturbAngle/noisyHeading/noisyRate` | `disturbances_sea_factor` / `set_sea_state` / `disturb_angle` / `noisy_heading` / `noisy_rate` | |
| `Scenario` 等 5 个场景结构 | `scenario_t` 等 | `std::string name` 改 `char name[32]`，其余字段名保持 |
| `defaultMatrix()` 返回 vector | `scenarios_default_matrix(out, cap)` 返回个数 | 容量不足截断 |
| `Simulator` | `simulator_t` + `simulator_init` / `simulator_free` | 含堆缓冲，初始化后请勿按值复制 |
| `Sample/SimResult/IdentResult/EscResult/TuneSample/TuneResult/ManeuverResult/TrialResult/ValidationResult` | `sample_t/sim_result_t/.../validation_result_t` | 字段名全部保留原名 |
| `runStep/runIdent/runEsc/runTuneConvergence/runManeuver/runIdentTrial/runValidation` | `simulator_run_step` / `run_ident` / `run_esc` / `run_tune_convergence` / `run_maneuver` / `run_ident_trial` / `run_validation` | 结果按值返回；堆数组成员须调 `sim_result_free` / `tune_result_free` |
| `exportCsv` 两个重载 | `simulator_export_csv` + 内部 `simulator_export_samples_csv_` | 路径 `std::string` 改 `const char*` |

### 4.11 调试 CLI

`tuner_debug_cli.cpp` → `tuner_debug_cli.c`：`std::istringstream` 的 `>>` 解析改空白分词 + `strtod`；`std::string` 改定长字符数组 + `strcmp` 分派；`std::getline` 改 `fgets`（行缓冲 1024 字节，见 §8）。命令集与输出格式逐字不变。

## 5. 构建系统变更

| 文件 | 变更 |
|------|------|
| `control/CMakeLists.txt` | `project(... C CXX)` 增加 C 语言；新增 `CMAKE_C_STANDARD 99`（`C_STANDARD_REQUIRED ON`、`C_EXTENSIONS OFF`）；`ar_headers` 警告选项按 `COMPILE_LANG_AND_ID` 拆分为 C/CXX 两组（均 `-Wall -Wextra -Wpedantic`，Debug 配置）；新增 `check_library_exists(m sqrt ...)` 探测 libm；`cmake_minimum_required` 3.14 → 3.15（`COMPILE_LANG_AND_ID` 需要） |
| `control/sim/CMakeLists.txt` | `ar_sim` 源文件 `main.cpp` → `main.c`；警告选项改 `COMPILE_LANG_AND_ID:C`；`AR_HAVE_LIB_M` 为真时链接 `m` |
| `control/tools/CMakeLists.txt` | `ar_tuner_debug` 源文件 `tuner_debug_cli.cpp` → `.c`；警告选项与 libm 处理同上 |
| `control/tests/CMakeLists.txt` | 未改动（测试仍为 C++17，链接 gtest 不变） |

## 6. 集成期修复

移植集成过程中发现并修复的实际问题，均不改变算法行为：

1. **C 链接缺 libm**。C++ 目标由 libstdc++ 隐式带入 libm，纯 C 可执行目标（ar_sim、ar_tuner_debug）直接使用 `sqrt/sin/fabs` 等会报未定义引用。修复：`check_library_exists(m sqrt ...)` 探测后条件链接 `m`（见 §5），Windows 等无 libm 平台不受影响。

2. **`auto_tuner_ring_buffer_clear` 补 `memset`**。原 C++ 环形缓冲成员声明 `buf_[N] = {}`（NSDMI），构造即将 3000 个槽位清零，槽位始终有定义；C 无 NSDMI，`clear` 只复位游标会让未写槽位保持不确定值，触发 `-Wmaybe-uninitialized`。修复：在 `auto_tuner_ring_buffer_clear` 中补 `memset(self->buf_, 0, sizeof self->buf_)` 复现清零语义。行为等价：`at()` 只读 `size_` 范围内的已写槽位，对输出无影响。

3. **`tuner_debug_cli.c` 主循环补 `fflush(stdout)`**。C++ 中 `std::cin` 与 `std::cout` 默认 tie，每次请求输入前自动冲刷 stdout；C 无此语义，管道/脚本模式下 stdout 为全缓冲，缺了冲刷会导致验收脚本（tuner_debug_accept.py）读不到响应而死锁。修复：主循环在 `fgets` 前补 `fflush(stdout)`，逐字复现 tie 语义。

## 7. 验证结果

以下全部为实测结果（构建目录 `control/build/` 与 `control/build-asan/`）。

### 7.1 构建与单元/冒烟测试

| 工具链 | 构建 | ctest | 说明 |
|--------|------|-------|------|
| Release | 全目标零警告 | 117 项中 115 通过 | 111 个 gtest 用例全过 |
| ASAN | 全目标零警告 | 117 项中 115 通过 | 同上 |

仅有的两个 FAIL 为 `sim_all`、`sim_validate` 场景冒烟：`step_slow` 调节时间 35.72 s 超过 30 s 阈值、`typical_dist` 操舵频次 12 次/min 超过 6 次/min 阈值。经与 C++ 基线二进制对拍，两项失败的数值与退出码移植前后**逐字一致**，确认为分支既有问题，与本次移植无关（见 §9）。

### 7.2 脚本验收

| 验收项 | 结果 |
|--------|------|
| `control/tools/tuner_debug_accept.py`（ar_tuner_debug 全命令验收） | 49 PASS / 0 FAIL |
| `control/tools/tests/test_esc_monitor.py` | 20 项全过 |

### 7.3 行为对拍（与 C++ 基线二进制比对）

| 对拍项 | 结果 |
|--------|------|
| `ar_sim --tune`（1200 s）导出的 tune.csv | 与基线逐字节一致 |
| `ar_sim` 的 step_typical / --ident / --esc / --all / --validate stdout | 逐字节一致（唯一例外：`maxStepμs` 耗时列为固有非确定项） |
| `ar_tuner_debug` 全 33 条命令批量输出 | 逐字节一致（含 pty 交互模式） |
| 模块级对拍：nomoto_plant/disturbances 89 行 `%.17g` 输出、八组场景 CSV | 逐字节一致 |

## 8. 已知差异与使用注意

以下为移植引入的**接口形态变化**（非行为变化），使用方必须知晓：

1. **C 无默认实参**。`autopilot_core_start_identify_trial` 须显式传 `(dz, phiz, cycles)`，原默认调用对应 `(20, 20, 4)`；机动预置序列工厂（zigzag 等）与 `simulator_run_esc` / `run_tune_convergence`（`leg_sec`）、`run_ident_trial` 等 likewise 须传全部参数，工厂另须由调用方提供输出数组与容量。

2. **定长容量上限**。增益调度表（`GAIN_SCHEDULE_MAX_POINTS`）、机动航段（`MANEUVER_SEQUENCER_MAX_LEGS`）、存储调度表（`PARAM_STORE_MAX_SCHED_POINTS`）均为 32 项上限，超出截断；原 `std::vector` 无上限，仅在超过 32 项时可观测到差异（默认配置最大需求 14 项，裕量充足）。

3. **堆数组结果须显式释放**。`sim_result_t` / `tune_result_t` 内含 malloc 数组，用完须调 `sim_result_free` / `tune_result_free`；`simulator_t` 自有缓冲 `lastSamples` 配套 `simulator_free`。含堆缓冲的结构体初始化后不得按值复制（浅拷贝会双重释放）。

4. **CLI 行缓冲定长**。`ar_tuner_debug` 每行命令上限 1024 字节（原 `std::getline` 无上限）；正常命令远短于此，仅超长行会被截断。

## 9. 遗留事项

1. **文档未同步**。`docs/` 与 `control/控制算法开发文档.md`、`control/控制算法代码说明文档.md` 仍引用旧 `.hpp` 文件名与 C++ 类名——其中算法语义描述仍然有效，代码定位请按本文档 §4 对照表映射；如需全量刷新，另行立项处理。

2. **衍生产物未更新**。`pdf_output/` 未按新文档重生成；`CONTROL.md` / `CONTEXT.md` 未同步本次移植。

3. **分支既有冒烟 FAIL**。`sim_all` / `sim_validate` 两个场景冒烟失败（`step_slow` 调节时间、`typical_dist` 操舵频次超阈值）为基线既有问题，非移植引入，待控制组跟进。
