# ESC 代码函数实现流程文档

> 本文档面向代码阅读与维护，逐函数说明 ESC（极值搜索控制）自动调参模块的作用、输入输出与调用关系，并给出每拍主流程与窗末结算流程的完整实现框架。
>
> **事实来源约定**：一切行为描述均与源码严格对齐——`control/include/auto_tuner.h`（ESC 全部实现，C99 header-only，全部函数 `static inline`，共 643 行），引用格式 `auto_tuner.h:行号`。上层集成点见 `control/include/autopilot_core.h`。（本模块由 C++17 移植为 C99：原 `AutoTuner` 类 → `auto_tuner_t`，方法 → `auto_tuner_<snake_case>(self, ...)`，对照表见 `control/C语言移植修改记录.md` §4.7。）数学推导（为什么这样做）见 `docs/ESC方案数学推导与算法实现详解.md`，本文只回答"代码怎么跑"。

**目录**

- [1. 模块总览](#1-模块总览)
- [2. 实现框架与数据流](#2-实现框架与数据流)
- [3. 对外接口（3 个动作）](#3-对外接口3-个动作)
- [4. 内部机制函数详解](#4-内部机制函数详解)
- [5. 工具函数与数据结构](#5-工具函数与数据结构)
- [6. 状态变量总表](#6-状态变量总表)
- [7. 生命周期与时序](#7-生命周期与时序)
- [8. 安全防线汇总](#8-安全防线汇总)
- [9. 逐函数执行流程图](#9-逐函数执行流程图)

---

## 1. 模块总览

ESC 自动调参由单个结构体 `auto_tuner_t`（`auto_tuner.h:135-164`）承载，全部逻辑为该头文件内的 `static inline` 函数族，无堆分配、无外部依赖（仅依赖 `nomoto_identifier_t` 的快照投影与 `angle_utils.h`），满足 ECU 部署约束。

模块在三层调参架构中承担**层 2（极点配置基线）+ 层 3（ESC 精调）**两个角色：

| 层 | 职责 | 对应函数 |
|---|---|---|
| 层 1 | 增益调度表（按船速×海况查名义值，兜底） | 不在本模块（`gain_schedule.h`） |
| 层 2 | RLS 辨识 $\hat K,\hat T$ → 极点配置解析反解 $K_p,K_d$，建立基线 | `auto_tuner_pole_placement()` + `auto_tuner_apply_estimate()` |
| 层 3 | 基线邻域内注入载波、实测性能梯度、连续微调 | `auto_tuner_esc_dither()` + `auto_tuner_accumulate()` + `auto_tuner_esc_step()` |

安全机制（稳定门、回退、漂移重基线、振荡门控）横切两层：`auto_tuner_stability_check()` / `auto_tuner_revert()` / `auto_tuner_rebase_esc()` / `oscillation_detector_t`。

### 设计沿革（源码头注释，`auto_tuner.h:1-19`）

- **P2**：`std::deque` → 固定环形数组（无堆分配）；ESC 升级为标准结构；
- **P4**：新增振荡检测器（C++ 时期为嵌套类 `OscillationDetector`，现为顶层 `oscillation_detector_t`），稳定门改用实测振荡幅值；
- **P11**：ESC 真正注入扰动（旧实现窗口内增益恒定、滤波器系数用错采样周期，梯度被衰减 2~3 个量级，调参结果与初值逐位相同）；
- **P12**：ESC 增益所有权——仅当 $\hat K,\hat T$ 漂移超阈值才显式重基线；振荡检测仅在航向参考稳定后喂入；
- **R1**：编排权从 `autopilot_core`（C++ 时期的 `AutopilotCore`）收回本模块——节拍计数、ESC 窗口、速度门控、增益所有权、漂移重基线、振荡门控全部内收，对外只剩 `auto_tuner_tick()` / `auto_tuner_establish_baseline()` / `auto_tuner_suspend()` 三个动作。

---

## 2. 实现框架与数据流

### 2.1 与上层（autopilot_core）的关系

`autopilot_core_t` 回归"模式状态机 + 机动编排 + 每拍转发"，每拍闭环只剩五步（`autopilot_core.h:90-133`，`autopilot_core_heading_control_step_()`）：

```
调度查询(schedKp/schedKd) → 喂辨识器 → auto_tuner_tick(&tuner_, &in) → 转发增益给 PD → PD 闭环
```

另外两个集成点：

- **模式切换**：切到 MANUAL/HOLD 时调 `auto_tuner_suspend(&self->tuner_)`（`autopilot_core.h:158`）；
- **辨识试验收官**：Z 形机动结束时调 `auto_tuner_establish_baseline(&self->tuner_, &snap)`（`autopilot_core.h:147`，`autopilot_core_finalize_ident_trial_()` 内），返回值映射试验 OK/FAILED。

### 2.2 模块内部数据流

```mermaid
flowchart LR
    subgraph per_tick["每拍路径（50 Hz）"]
        IN[tuner_input_t<br/>ref/heading/rudder/speed/dt<br/>schedKp/schedKd/id_snapshot_t]
        GATE[速度门控<br/>enabled_ 判定]
        BASE{基线已建立?}
        EST[auto_tuner_apply_estimate<br/>漂移检查→极点配置→稳定门]
        ACC[auto_tuner_accumulate<br/>成本样本+振荡检测+因果解调]
        WIN{窗口满?}
        SETTLE[auto_tuner_settle_window<br/>esc_step→稳定门→接受/回退]
        DITHER[auto_tuner_esc_dither<br/>叠加 sin/cos 载波]
        OUT[gain_command_t<br/>Kp/Kd 含载波]
    end
    IN --> GATE --> BASE
    BASE -- 否 --> FOLLOW[跟随调度值]
    BASE -- 是 --> EST
    FOLLOW --> ACC
    EST --> ACC --> WIN
    WIN -- 否 --> DITHER
    WIN -- 是 --> SETTLE --> DITHER --> OUT
```

关键时序特征：

- **扰动注入在每拍**（`auto_tuner_esc_dither`），不在窗末——载波在窗口内持续激励闭环；
- **解调在每拍**（`auto_tuner_accumulate` 内）——成本增量经 HPF 后立即与同相载波相乘累积，保证因果性；
- **结算在窗末**（每 $T_w=60\,\mathrm{s}$，3000 拍）——`auto_tuner_esc_step` 归一化梯度、LPF 平滑、积分更新，随后稳定门裁决接受或回退。

### 2.3 双参数正交解调

$K_p$ 用 $\sin(\omega t)$ 载波、$K_d$ 用 $\cos(\omega t)$ 载波（`auto_tuner_esc_dither`，`auto_tuner.h:468-469`），两载波正交，解调时分别与 $\sin/\cos$ 相关即可同时分离两个梯度分量（`auto_tuner_accumulate`，`auto_tuner.h:457-458`），无需分时轮询。

---

## 3. 对外接口（3 个动作）

R1 深化后，模块对外只暴露三个动作接口（`auto_tuner.h:568` 起），其余全部是只读查询或内部机制（C 无私有性，内部函数同样导出并在注释标注"内部"）。

### 3.1 `auto_tuner_tick(auto_tuner_t*, const tuner_input_t*) → gain_command_t`（`auto_tuner.h:574-617`）

**作用**：每控制拍调用一次，返回本拍应施加到 PD 控制器的增益（已含 ESC 扰动载波）。这是模块的主入口，内部按固定顺序完成七步：

1. **速度门控**（`:580`）：`enabled_ = (speedKn <= highSpeedDeactivateKn)`，默认 15 kn 以上去激活——高速时 ESC 与辨识评估全部停摆，增益直通；
2. **基线未建立时跟随调度值**（`:583`）：`cur_kp_/cur_kd_` 覆盖为 `schedKp/schedKd`。基线建立后**不再跟随**——增益所有权移交 ESC（P12），防止调度表每拍覆盖 ESC 的调整成果；
3. **周期辨识评估**（`:586-590`）：仅当 `enabled_ && id.excited && id.valid` 三条件同时满足才调 `auto_tuner_apply_estimate(drift_gate=true, force_rebase=false)`——即走"漂移检查"路径，漂移在阈值内不动基线；
4. **参考稳定度计时 + 误差计算**（`:594-596`）：`headingRefDeg` 变化时清零 `ref_age_sec_`，否则累加 `dt`；误差用 `ar_angle_diff_deg` 做角度回绕处理；
5. **性能样本累积**（`:597-598`）：调 `auto_tuner_accumulate(e, rudderDeg, ref_age_sec_ >= 30s)`——第三个参数是振荡检测门控：参考稳定满 30 s 才把误差喂给振荡检测器（机动期间的误差摆动是指令响应，不是闭环振荡）；
6. **ESC 窗口结算**（`:600-610`）：窗口拍数由 `windowSec/dt` 换算（默认 60/0.02=3000 拍），计数器 `win_counter_` 自维护，满窗调 `auto_tuner_settle_window()`；
7. **扰动注入并返回**（`:613-616`）：基线已建立时调 `auto_tuner_esc_dither(self, &Kp, &Kd)` 叠加载波（不持久化，只作用于本拍输出），返回 `gain_command_t`。

### 3.2 `auto_tuner_establish_baseline(auto_tuner_t*, const id_snapshot_t*) → bool`（`auto_tuner.h:624-628`）

**作用**：一次性评估辨识快照并建立基线。两个使用场景：P14 自动 Z 形辨识试验收官；人工标定注入。

与 `auto_tuner_tick()` 的周期评估共享 `auto_tuner_apply_estimate()` 内部路径，但语义不同：

| 维度 | `auto_tuner_tick()` 周期评估 | `auto_tuner_establish_baseline()` 一次性评估 |
|---|---|---|
| 漂移检查 | 做（`drift_gate=true`） | 不做（试验产出是明确的） |
| 振荡测量 | 用实测值 `oscillation_detector_amplitude()` | 以 0 传入（机动刚结束测量无效，由 ζ/ωn 代数条件把关） |
| ESC 重锚 | 仅重基线时 | 恒重锚（`force_rebase=true`） |

返回 `false` 表示快照不满足 `excited && valid`，或极点配置/稳定门未通过——调用方据此判定试验 FAILED，保持原增益。

### 3.3 `auto_tuner_suspend()`（`auto_tuner.h:633-637`）

**作用**：模式生命周期钩子，切出自动模式（MANUAL/HOLD）时调用。做三件事：

- `enabled_ = false`；
- `auto_tuner_rebase_esc()`：清空全部测量状态（窗口样本、解调累积、HPF 状态、梯度积分器）——**保留基线增益与基线估计**；
- `win_counter_ = 0`：窗口节拍重对齐。

它根治了旧 `disable()` 只翻标志位的问题（C++ 时期接口，已随移植取消）：手动操舵期间的旧测量若不清，会混进下一次自动模式的第一个窗口。

### 3.4 只读查询

| 函数 | 行号 | 作用 |
|---|---|---|
| `auto_tuner_enabled()` | `:312-314` | 速度门控当前状态 |
| `auto_tuner_baseline_established()` | `:317-319` | 基线是否建立（替代"增益偏离 1e-9 反推"的迂回断言） |
| `auto_tuner_current_gains()` | `:323-328` | 当前增益只读投影（不含载波），按值返回 `gain_command_t`，供测试与遥测 |
| `auto_tuner_compute_j()` | `:371-383` | 计算当前窗口的 ITAE 代价（见 §4.6） |
| `osc_detector_` 字段 | `:163` | 振荡检测器（C 结构体字段直读，原 C++ 的 `oscDetector()` 访问器随之取消） |

---

## 4. 内部机制函数详解

以下函数均为内部机制（C++ 时期为 `private`，R1 起；C 无私有性，全部导出并在注释标注"内部"，供 `tuner_debug_api.h` 驱动），正常路径只能经 `auto_tuner_tick()` / `auto_tuner_establish_baseline()` / `auto_tuner_suspend()` 驱动。

### 4.1 `auto_tuner_apply_estimate(K, T, osc_amp, drift_gate, force_rebase) → bool`（`auto_tuner.h:516-548`）

**作用**：评估并应用一组辨识估计——`auto_tuner_tick` 周期路径与 `auto_tuner_establish_baseline` 一次性路径的**共享实现**，两条路径的全部语义差异都折叠在 `drift_gate` / `force_rebase` 两个标志里。

执行顺序：

1. **漂移检查**（`:520-531`，仅 `drift_gate=true` 且已有基线）：若
$$|\hat K-K_{base}| \le 0.25\cdot\max(|K_{base}|,\,0.05)\quad\text{且}\quad|\hat T-T_{base}| \le 0.25\cdot\max(|T_{base}|,\,1.0)$$
则直接返回 false——漂移在 25% 阈值内时新旧极点配置差异在 ESC 自身修正能力范围内，交给 ESC 连续调参，不动基线（P12 漂移重基线策略；分母下限宏 `AUTO_TUNER_REBASELINE_K_FLOOR/T_FLOOR` 防止早期小估计把相对偏差放大到失真，`:59-60`）；
2. **极点配置**（`:532`）：`auto_tuner_pole_placement()` 解出候选 $K_p,K_d$，失败即拒；
3. **稳定门**（`:534`）：`auto_tuner_stability_check()` 四条件，不过即拒；
4. **接受**（`:537-540`）：`auto_tuner_set_baseline()` 更新基线增益，`baseline_established_=true`，`cur_kp_/cur_kd_` 切到新配置，`base_k_/base_t_` 记录本次基线对应的估计（作为后续漂移判据的基准）；
5. **重锚**（`:541-546`，`force_rebase || 已有旧基线`）：`auto_tuner_rebase_esc()` 清零 ESC 积分器与测量状态，窗口节拍重对齐。旧梯度是围绕旧增益旧模型测得的，不得施加到新基线。

### 4.2 `auto_tuner_settle_window(auto_tuner_t*, const id_snapshot_t*)`（`auto_tuner.h:552-566`）

**作用**：ESC 窗口结算，每 $T_w$ 执行一次（原 C++ 的 `AutopilotCore::escTrigger`，R1 内收）。

流程：

1. 守卫：`!enabled_ || !baseline_established_` 直接返回（`:554`）；
2. 取当前增益副本，调 `auto_tuner_esc_step(self, &Kp, &Kd)` 算出新候选增益（`:555-556`）；
3. **窗末稳定门**（`:557-561`）：用最新有效辨识估计 $\hat K,\hat T$（无效则以 0 传入使检查自然失败）+ 实测振荡幅值，对**新候选增益**做 `auto_tuner_stability_check`；
4. 过门：`cur_kp_/cur_kd_` 持久化为新增益（`:562`）；不过门：`auto_tuner_revert()` 回退到基线（`:565`）。

这是 ESC 微调永远走不出安全域的制度保证：**ESC 积分器可以任意走，但只有过稳定门的那一步才被持久化**。

### 4.3 `auto_tuner_accumulate(auto_tuner_t*, e, delta, osc_eligible)`（`auto_tuner.h:435-460`）

**作用**：每拍性能样本累积 + 因果解调，ESC 梯度估计的数据源头。三条支路：

**支路 1：ITAE 样本入窗**（`:437-444`）——向三个环形缓冲分别推入 $|e|$、$|\delta|$、$|\Delta\delta|$，供窗末 `auto_tuner_compute_j()` 使用；`prev_delta_` 维护舵角差分。

**支路 2：振荡检测喂入**（`:446`）——仅当 `osc_eligible=true`（参考稳定满 30 s）才把带符号误差喂给 `oscillation_detector_t`。

**支路 3：ESC 因果解调**（`:448-459`，仅 `enabled_`）——P11 整改的核心：

- 本拍成本增量 $c_k = \big(t|e| + w_U|\delta| + w_{D u}|\Delta\delta|\big)\,dt$，与 `auto_tuner_compute_j` 被积函数严格一致（`:450-451`）；
- 一阶高通（后向欧拉，系数 $\alpha_H=\tau_H/(\tau_H+dt)$ 按**控制周期**计算）去除直流/慢漂分量：`hpf_y_ = α_H·(hpf_y_ + c - hpf_c_prev_)`（`:453-455`）；
- 与本拍载波同相相关累积：`demod_kp_sum_ += hpf_y_·sin(φ)`、`demod_kd_sum_ += hpf_y_·cos(φ)`（`:457-458`）。

P11 的历史教训写在注释里：旧实现把按 `dt` 设计的 HPF/LPF 用在每 60 s 才来一个的样本上，梯度被衰减 2~3 个数量级，调参结果与初值逐位相同——所以解调必须每拍做，系数必须按真实采样周期算。

### 4.4 `auto_tuner_esc_dither(auto_tuner_t*, double* Kp, double* Kd)`（`auto_tuner.h:466-472`）

**作用**：每拍扰动注入，经典摄动 ESC 的激励端。

```
Kp *= 1 + a·sin(φ)     // a = escAmp = 0.05
Kd *= 1 + a·cos(φ)     // 正交载波
φ  += ω·dt             // ω = escFreq = 0.05 rad/s，周期 ≈ 125.7 s
```

要点：

- **相对摄动**：载波以比例形式（±5%）叠加，增益量级变化时扰动自动缩放；
- **不持久化**：修改的是 `auto_tuner_tick()` 里的输出副本，`cur_kp_/cur_kd_` 本体不带载波——载波只是"探针"，不是增益的一部分；
- **相位连续性**：相位超过 $2\pi$ 回绕（`:471`），且 `auto_tuner_rebase_esc()` 故意不清 `esc_phase_`，避免重锚拍载波突跳（`:412-413` 注释）。

### 4.5 `auto_tuner_esc_step(auto_tuner_t*, double* Kp, double* Kd)`（`auto_tuner.h:479-511`）

**作用**：窗末梯度结算与积分更新，ESC 的"决策"环节。五步：

1. **记录本窗代价**（`:484`）：`last_j_ = auto_tuner_compute_j(self)`（观测用）；
2. **梯度归一化**（`:485-490`）：解调累积量换算为梯度估计
$$\hat g = \frac{2}{a\cdot N}\sum_k y_k\cdot\text{载波}_k$$
系数 2 来自正弦相关器的幅值还原，$a$ 是摄动幅值，$N$ 是窗口拍数。这是"代价对增益相对摄动的偏导"的实测估计；
3. **LPF 平滑**（`:491-494`）：梯度估计经一阶低通，系数 $\alpha_L = T_w/(\tau_L+T_w)$ 按**窗口周期**计算（输入每 60 s 才到达一次，这是与 HPF 不同的时基，P11 整改点之一）；
4. **梯度下降 + 幅值约束**（`:496-501`）：$K_{new} = K - \eta\hat g$，经 `auto_tuner_clamp_update()` 限制单次更新幅度，再 clamp 到非负；
5. **清窗**（`:502-510`）：三个环形缓冲、HPF 状态、解调累积全部清零——下一窗从零开始（**非重叠窗**设计）。

### 4.6 `auto_tuner_compute_j(const auto_tuner_t*) → double`（`auto_tuner.h:371-383`）

**作用**：计算当前窗口的 ITAE 代价

$$J=\int_0^{T_w}\big(t\,|e(t)| + w_U|\delta(t)| + w_{Du}|\dot\delta(t)|\big)\,dt$$

逐拍遍历三个环形缓冲求和。时间权重 $t$ 使误差越晚消除惩罚越重（ITAE 的标准性质，压制长尾巴）；$w_U=0.01$、$w_{Du}=0.005$ 把操舵能耗与舵机动作率折进代价，防止 ESC 为了追求航向精度把增益推高到伤舵机的区域。导出的内部函数，主要供观测与 `auto_tuner_esc_step` 记录。

### 4.7 `auto_tuner_pole_placement(K, T, zeta, wn, double* Kp, double* Kd) → bool`（`auto_tuner.h:335-345`）

**作用**：层 2 极点配置，模块级函数（原 C++ 静态成员函数），**全仓库公式唯一定义处**（仿真场景安装调度表也应调此处）：

$$K_p=\frac{\omega_n^2 T}{K},\qquad K_d=\frac{2\zeta\omega_n T - 1}{K}$$

- 前置检查：$K,T$ 有限且 $|K|,|T|\ge 10^{-6}$，否则返回 false（P6）；
- $K_d$ clamp 到 $\ge 0$（`:343`）：负 $K_d$ 会反向放大振荡（模型慢到 $2\zeta\omega_n T<1$ 时公式给出负值，物理上宁可不要微分项）。

### 4.8 `auto_tuner_stability_check(const auto_tuner_t*, K, T, Kp, Kd, osc_amp) → bool`（`auto_tuner.h:350-365`）

**作用**：§3.10.7 稳定门，四条件全满足才接受。详见本文档 §8 与专项讨论；此处列要点：

- 前置合法性：$K,T$ 有限、非近零，$K_p>0$；
- 用候选参数反推闭环名义模态 $\omega_n=\sqrt{K_p K/T}$、$\zeta=(1+K_d K)/(2\sqrt{T K_p K})$；
- 三道门槛：$\zeta\ge 0.6$（阻尼下限）、$\omega_n\le 0.5$ rad/s（带宽上限，保护舵机）、实测振荡峰-峰 $\le 5°$（与模型无关的兜底）。

两个调用点：`auto_tuner_apply_estimate`（建基线前）与 `auto_tuner_settle_window`（ESC 步持久化前）。

### 4.9 `auto_tuner_revert(const auto_tuner_t*, double* Kp, double* Kd)`（`auto_tuner.h:405-408`）

**作用**：回退——把增益恢复为基线值 `baseline_kp_/baseline_kd_`。仅在 `auto_tuner_settle_window` 稳定门不通过时调用。基线始终是"最近一次通过全部检查的增益"，因此回退目标天然安全。

### 4.10 `auto_tuner_rebase_esc(auto_tuner_t*)`（`auto_tuner.h:414-426`）

**作用**：ESC 状态重锚——清零梯度积分器、HPF 状态、解调累积、窗口样本、`prev_delta_`。**保留**基线增益、`cur_kp_/cur_kd_`、基线估计与载波相位。

两个调用点：显式重基线（`auto_tuner_apply_estimate`）与模式挂起（`auto_tuner_suspend`）。理由：旧梯度与旧窗口成本围绕旧增益旧模型测得，继续积分会把陈旧信息施加到新基线；相位不清是为了载波连续。

### 4.11 `auto_tuner_clamp_update(const auto_tuner_t*, new_val, old_val) → double`（`auto_tuner.h:394-402`）

**作用**：单次更新幅值限制，$|\Delta| \le \max(|old|\cdot 10\%,\ 10^{-3})$。

P11 整改点在注释里：`old==0` 时纯比例上限为 0 会**永久锁死更新**（典型场景：极点配置把 $K_d$ 钳到 0，此后 ESC 永远无法把 $K_d$ 调起来），所以加绝对下限 `absMinUpdate=1e-3`。这是 ESC 的"最大步长"安全绳——即使梯度估计被噪声污染，单窗增益变化也不超过 10%。

---

## 5. 工具函数与数据结构

### 5.1 `oscillation_detector_t`（顶层结构体，`auto_tuner.h:126-133`；原 C++ 嵌套类 `AutoTuner::OscillationDetector`）

**作用**：基于航向误差的峰-峰幅值估计，为稳定门提供与模型无关的实测振荡指标（P4）。

算法（`oscillation_detector_update(&d, e, dt)`，`:204-227`）：

- 按符号跟踪正半周峰值 `max_pos_` 与负半周谷值 `min_neg_`；
- **过零结算**：符号翻转时，刚结束的半周期峰值归档（`last_pos_peak_/last_neg_peak_`）；负半周结束时计算跨完整周期的峰-峰值 `pp`；
- 幅值更新策略**保守**：`pp` 大于当前估计则立即取大，否则按 $0.9/0.1$ 平滑衰减——振荡起来立刻可见，消失时缓慢确认；
- P11：`oscillation_detector_reset()`（`:194-198`）同时清空历史峰，避免上一窗口峰值泄漏进下一窗口。

### 5.2 `auto_tuner_ring_buffer_t`（`auto_tuner.h:92-97`）

固定容量环形数组（原 C++ 模板 `RingBuffer<double, 3000>` 的具体化），替代 `std::deque`，**无堆分配**（P2，ECU 友好）。容量由宏 `AUTO_TUNER_WIN_N` 固定（`:51`）；`auto_tuner_ring_buffer_push()` 覆盖最旧样本，`auto_tuner_ring_buffer_at()` 按写入顺序（最旧→最新）访问（操作函数 `:168-189`）。模块内实例化为三个 3000 点缓冲（`window_err_/window_delta_/window_d_delta_`，60 s / 0.02 s，`:157-159`）。

### 5.3 `id_snapshot_t` / `tuner_input_t` / `gain_command_t`（`auto_tuner.h:65-90`）

- `id_snapshot_t`：辨识器的只读投影（`excited`/`valid`/`K`/`T`）。**本模块不持有辨识器**——由调用方每拍喂数据并组装快照传入，保持模块间单向依赖；
- `tuner_input_t`：每拍输入打包（参考/实际航向、舵角、船速、`dt`、调度名义值、辨识快照）；
- `gain_command_t`：每拍输出（含载波的 $K_p,K_d$）。

---

## 6. 状态变量总表

| 变量 | 初值 | 含义 | 谁写 | 谁清 |
|---|---|---|---|---|
| `cur_kp_/cur_kd_` | 0 | 当前增益（基线建立后 ESC 拥有） | `auto_tuner_tick`/`auto_tuner_apply_estimate`/`auto_tuner_settle_window` | `auto_tuner_reset` |
| `baseline_kp_/baseline_kd_` | 0 | 基线增益（回退目标） | `auto_tuner_set_baseline`（经 `auto_tuner_apply_estimate`） | `auto_tuner_reset` |
| `base_k_/base_t_` | 0 | 基线对应的 K/T 估计（漂移判据基准） | `auto_tuner_apply_estimate` | `auto_tuner_reset` |
| `baseline_established_` | false | 基线建立标志 | `auto_tuner_apply_estimate` | `auto_tuner_reset` |
| `enabled_` | false | 速度门控状态 | `auto_tuner_tick`/`auto_tuner_suspend` | `auto_tuner_reset` |
| `esc_phase_` | 0 | 载波相位 (rad) | `auto_tuner_esc_dither` | `auto_tuner_reset`（`auto_tuner_rebase_esc` 故意不清） |
| `grad_kp_/grad_kd_` | 0 | LPF 后的梯度估计 | `auto_tuner_esc_step` | `auto_tuner_reset`/`auto_tuner_rebase_esc` |
| `hpf_c_prev_/hpf_y_` | 0 | HPF 状态 | `auto_tuner_accumulate` | `auto_tuner_reset`/`auto_tuner_esc_step`/`auto_tuner_rebase_esc` |
| `demod_kp_sum_/demod_kd_sum_/demod_count_` | 0 | 解调累积 | `auto_tuner_accumulate` | `auto_tuner_reset`/`auto_tuner_esc_step`/`auto_tuner_rebase_esc` |
| `window_err_/window_delta_/window_d_delta_` | 空 | ITAE 样本窗（3000 点环形） | `auto_tuner_accumulate` | `auto_tuner_reset`/`auto_tuner_esc_step`/`auto_tuner_rebase_esc` |
| `prev_delta_` | 0 | 舵角差分基准 | `auto_tuner_accumulate` | `auto_tuner_reset`/`auto_tuner_rebase_esc` |
| `win_counter_` | 0 | 窗口节拍计数 | `auto_tuner_tick` | `auto_tuner_reset`/`auto_tuner_suspend`/`auto_tuner_apply_estimate` |
| `prev_ref_/ref_age_sec_` | 0 | 参考变化检测与稳定计时 | `auto_tuner_tick` | `auto_tuner_reset` |
| `osc_detector_` | — | 振荡检测器 | `auto_tuner_accumulate`（门控） | `auto_tuner_reset` |
| `last_j_` | 0 | 上窗代价（观测） | `auto_tuner_esc_step` | `auto_tuner_reset` |

### 策略常量（宏，行为不变、不新增可调面，`auto_tuner.h:53-63`；原 C++ 类内 `constexpr`）

| 常量 | 值 | 含义 |
|---|---|---|
| `AUTO_TUNER_REBASELINE_TOL` | 0.25 | K/T 相对漂移超 25% 才显式重基线 |
| `AUTO_TUNER_REBASELINE_K_FLOOR` / `AUTO_TUNER_REBASELINE_T_FLOOR` | 0.05 / 1.0 | 相对漂移分母下限（防早期小估计失真） |
| `AUTO_TUNER_OSC_REF_SETTLE_SEC` | 30.0 | 参考稳定满 30 s 才喂入振荡检测（覆盖典型船约 4T 调节时间） |

---

## 7. 生命周期与时序

### 7.1 典型会话

```mermaid
sequenceDiagram
    participant Core as autopilot_core_t
    participant T as auto_tuner_t
    participant PD as pd_controller_t
    Note over T: 未建基线：增益跟随调度表
    Core->>T: auto_tuner_tick(input)  [每拍 50 Hz]
    T-->>Core: gain_command_t(schedKp, schedKd)
    Core->>T: autopilot_core_start_identify_trial → Z 形机动
    Core->>T: auto_tuner_establish_baseline(snapshot)  [机动收官]
    T->>T: pole_placement → stability_check → set_baseline → rebase_esc
    Note over T: 基线建立：ESC 获得增益所有权
    loop 每 3000 拍一个窗口
        Core->>T: auto_tuner_tick(input)
        T->>T: auto_tuner_accumulate（成本+解调）→ auto_tuner_esc_dither（载波）
        T-->>Core: gain_command_t(Kp·(1+a·sin), Kd·(1+a·cos))
        Note over T: 窗末：settle_window → esc_step → 稳定门<br/>过门持久化 / 不过门 revert 回退
    end
    Core->>T: auto_tuner_suspend()  [切 MANUAL/HOLD]
    T->>T: 清测量状态，保留基线
```

### 7.2 三个时间尺度

| 尺度 | 周期 | 发生的事 |
|---|---|---|
| 控制拍 | 20 ms（50 Hz） | 载波注入、成本累积、HPF、解调累积、振荡检测 |
| 评估窗口 | 60 s（3000 拍） | 梯度归一化、LPF、积分更新、稳定门、接受/回退 |
| 重基线 | 事件驱动 | K/T 漂移超 25% 或辨识试验收官 → 极点配置 + 重锚 |

载波周期 ≈125.7 s 约为窗口的 2 倍——每窗仅覆盖约半个载波周期（0.477 个），整周期均值事实不严格成立；载波相位跨窗连续使残余误差逐窗轮转、近似零均值涨落（偏置转化为方差，详见数学推导文档 §4）。

---

## 8. 安全防线汇总

按数据流向，一组候选增益从产生到持久化要过的关卡：

1. **辨识合理性**：`id_snapshot_t.valid`（$K\in(0,2]$、$T\in[1,60]$，由 `nomoto_identifier_t` 保证）+ `excited`；
2. **极点配置合法性**：`auto_tuner_pole_placement` 前置检查 + $K_d\ge 0$ clamp；
3. **稳定门（建基线）**：`auto_tuner_apply_estimate` 内 `auto_tuner_stability_check` 四条件；
4. **速度门控**：>15 kn 时 ESC 与评估整体停摆；
5. **更新限幅**：`auto_tuner_clamp_update` 单窗 ≤10%（含绝对下限防锁死）；
6. **稳定门（窗末）**：`auto_tuner_settle_window` 对 ESC 新增益再做 `auto_tuner_stability_check`，含实测振荡 ≤5°；
7. **回退**：不过门即 `auto_tuner_revert` 到基线——基线本身必然曾通过全部检查；
8. **振荡门控**：参考机动期间 osc 测量不喂入，避免把指令响应误判为闭环振荡；
9. **重锚隔离**：重基线/挂起时 `auto_tuner_rebase_esc` 清零，陈旧梯度不得跨基线使用。

设计原则一句话：**ESC 积分器是"提案者"，稳定门是"裁决者"，基线是"最后的安全岛"**——任何一步出问题，系统最多损失一个窗口（60 s）的微调进度，不会损失稳定性。

---

## 9. 逐函数执行流程图

本章为每个函数配一张执行流程图，图题即该函数的**作用**，节点内标注关键行号。按调用频率排序：每拍执行 → 窗末执行 → 事件驱动 → 工具函数。

### 9.1 `auto_tuner_tick()` —— 模块主入口：每拍编排全部机制并给出本拍增益

```mermaid
flowchart TD
    A["tuner_input_t 进入<br/>(:574)"] --> B["① 速度门控<br/>enabled_ = speed ≤ 15kn (:580)"]
    B --> C{"② 基线已建立?<br/>(:583)"}
    C -- 否 --> D["跟随调度值<br/>cur_kp/cur_kd ← schedKp/schedKd"]
    C -- 是 --> E{"③ enabled_ 且<br/>id.excited 且 id.valid?<br/>(:586)"}
    D --> F
    E -- 是 --> G["auto_tuner_apply_estimate(drift_gate=true)<br/>周期辨识评估 (:587-589)"]
    E -- 否 --> F
    G --> F["④ 参考稳定计时 +<br/>误差 e = ar_angle_diff_deg (:594-596)"]
    F --> H["⑤ auto_tuner_accumulate(e, δ,<br/>osc_eligible=ref_age≥30s) (:597-598)"]
    H --> I{"⑥ win_counter_ ≥<br/>3000 拍? (:607)"}
    I -- 是 --> J["auto_tuner_settle_window()<br/>窗末结算 (:609)"]
    I -- 否 --> K
    J --> K["⑦ 取 cur_kp/cur_kd 副本 (:613)"]
    K --> L{"基线已建立?<br/>(:614)"}
    L -- 是 --> M["auto_tuner_esc_dither(&Kp,&Kd)<br/>叠加 sin/cos 载波"]
    L -- 否 --> N
    M --> N["返回 gain_command_t(Kp,Kd)<br/>含载波 (:615-616)"]
```

### 9.2 `auto_tuner_accumulate()` —— 每拍数据源：成本样本入窗 + 振荡检测喂入 + ESC 因果解调

```mermaid
flowchart TD
    A["输入 e, δ, osc_eligible (:435)"] --> B["舵角差分 dδ = δ - prev_delta_<br/>窗内时刻 t (:437-439)"]
    B --> C["支路1：ITAE 样本入窗<br/>push |e|, |δ|, |dδ| (:441-443)"]
    C --> D{"支路2：osc_eligible?<br/>(:446)"}
    D -- 是 --> E["oscillation_detector_update(e)<br/>参考稳定 30s 后才喂入"]
    D -- 否 --> F
    E --> F{"支路3：enabled_?<br/>(:448)"}
    F -- 否 --> G["返回（调度直通期<br/>不做解调）"]
    F -- 是 --> H["本拍成本增量<br/>c = (t|e| + wU|δ| + wDu|dδ|)·dt (:450)"]
    H --> I["一阶 HPF 去直流<br/>α 按控制周期 dt 计算 (:453-455)"]
    I --> J["同相相关累积<br/>Σ+= y·sin(φ)  /  Σ+= y·cos(φ) (:457-458)"]
    J --> K["demod_count_++ (:459)"]
```

### 9.3 `auto_tuner_esc_dither()` —— 激励端：每拍把 ±5% 正交载波叠加到输出增益（不持久化）

```mermaid
flowchart TD
    A["输入输出指针 Kp, Kd (:466)"] --> B{"enabled_?<br/>(:467)"}
    B -- 否 --> C["直接返回"]
    B -- 是 --> D["Kp *= 1 + a·sin(φ)<br/>Kd *= 1 + a·cos(φ) (:468-469)<br/>相对摄动，a=5%"]
    D --> E["相位推进 φ += ω·dt (:470)"]
    E --> F{"φ > 2π?<br/>(:471)"}
    F -- 是 --> G["φ -= 2π<br/>保持相位连续"]
    F -- 否 --> H
    G --> H["返回（副本带载波，<br/>cur_kp_/cur_kd_ 本体不变）"]
```

### 9.4 `auto_tuner_settle_window()` —— 窗末裁决：ESC 步进 → 稳定门 → 持久化或回退

```mermaid
flowchart TD
    A["窗口满触发 (:552)"] --> B{"enabled_ 且<br/>baseline_established_?<br/>(:554)"}
    B -- 否 --> C["直接返回"]
    B -- 是 --> D["取 cur_kp/cur_kd 副本 (:555)"]
    D --> E["auto_tuner_esc_step(&Kp,&Kd)<br/>梯度结算+积分更新 (:556)"]
    E --> F["取最新辨识估计 Khat/That<br/>(无效则以 0 传入) (:557-558)"]
    F --> G{"auto_tuner_stability_check<br/>(Khat,That,Kp,Kd,osc实测)<br/>四条件全过? (:559-561)"}
    G -- 是 --> H["接受：cur_kp_/cur_kd_ ← 新增益<br/>ESC 更新持久化 (:562)"]
    G -- 否 --> I["auto_tuner_revert()<br/>回退到基线 (:565)"]
```

### 9.5 `auto_tuner_esc_step()` —— 窗末决策：解调累积 → 归一化梯度 → LPF → 限幅积分 → 清窗

```mermaid
flowchart TD
    A["输入输出指针 Kp, Kd (:479)"] --> B{"enabled_?<br/>(:482)"}
    B -- 否 --> C["直接返回"]
    B -- 是 --> D["last_j_ = auto_tuner_compute_j()<br/>记录本窗代价 (:484)"]
    D --> E["梯度归一化 (:485-490)<br/>ĝ = 2·Σ(y·载波)/(a·N)"]
    E --> F["LPF 平滑梯度 (:491-494)<br/>α 按窗口周期 60s 计算"]
    F --> G["梯度下降 (:496-497)<br/>K_new = K - η·ĝ"]
    G --> H["auto_tuner_clamp_update 限幅 ±10%<br/>再 clamp 非负 (:498-501)"]
    H --> I["清窗：环形缓冲/HPF/解调累积<br/>全部归零，非重叠窗 (:502-510)"]
```

### 9.6 `auto_tuner_apply_estimate()` —— 辨识评估共享路径：漂移检查 → 极点配置 → 稳定门 → 建基线/重锚

```mermaid
flowchart TD
    A["输入 K,T,osc_amp,<br/>drift_gate,force_rebase (:516)"] --> B{"drift_gate 且已有基线<br/>且 K,T 漂移 ≤25%?<br/>(:520-528)"}
    B -- 是 --> C["返回 false<br/>漂移在阈值内，ESC 自治 (:529)"]
    B -- 否 --> D{"auto_tuner_pole_placement<br/>解出 Kp2,Kd2?<br/>(:532)"}
    D -- 否 --> E["返回 false（P6）"]
    D -- 是 --> F{"auto_tuner_stability_check<br/>四条件全过?<br/>(:534)"}
    F -- 否 --> G["返回 false（P4/§3.10.7）"]
    F -- 是 --> H["set_baseline +<br/>baseline_established_=true<br/>cur_kp/cur_kd ← 新配置 (:537-539)"]
    H --> I["base_k_/base_t_ ← K,T<br/>记录漂移判据基准 (:540)"]
    I --> J{"force_rebase 或<br/>已有旧基线?<br/>(:541)"}
    J -- 是 --> K["auto_tuner_rebase_esc() +<br/>win_counter_=0<br/>积分器清零重锚 (:544-545)"]
    J -- 否 --> L
    K --> L["返回 true"]
```

### 9.7 `auto_tuner_establish_baseline()` —— 一次性建基线入口：辨识试验收官 / 人工标定注入

```mermaid
flowchart TD
    A["输入 id_snapshot_t (:624)"] --> B{"snap.excited<br/>且 snap.valid?<br/>(:625)"}
    B -- 否 --> C["返回 false<br/>试验判 FAILED，保持原增益"]
    B -- 是 --> D["auto_tuner_apply_estimate(K, T, osc=0,<br/>drift_gate=false, force_rebase=true)<br/>(:626-627)"]
    D --> E{"返回值"}
    E -- true --> F["基线建立<br/>（振荡条件以 0 传入，<br/>由 ζ/ωn 代数条件把关）"]
    E -- false --> G["极点配置/稳定门未过<br/>保持原增益"]
```

### 9.8 `auto_tuner_suspend()` —— 模式生命周期钩子：切出自动模式时清测量状态、保留基线

```mermaid
flowchart TD
    A["切 MANUAL/HOLD 触发 (:633)"] --> B["enabled_ = false (:634)"]
    B --> C["auto_tuner_rebase_esc()<br/>清窗口样本/解调累积/HPF/梯度 (:635)"]
    C --> D["win_counter_ = 0<br/>窗口节拍重对齐 (:636)"]
    D --> E["返回<br/>保留：baseline_kp_/kd_、base_k_/t_"]
```

### 9.9 `auto_tuner_pole_placement()` —— 层 2 解析基线：由 K,T 反解 PD 增益（全仓库公式唯一定义处）

```mermaid
flowchart TD
    A["输入 K,T,ζ,ωn (:335)"] --> B{"K,T 有限?<br/>(:339)"}
    B -- 否 --> Z["返回 false"]
    B -- 是 --> C{"|K|,|T| ≥ 1e-6?<br/>(:340)"}
    C -- 否 --> Z
    C -- 是 --> D["Kp = ωn²·T/K (:341)"]
    D --> E["Kd_raw = (2ζωn·T - 1)/K (:342)"]
    E --> F{"Kd_raw < 0?<br/>(:343)"}
    F -- 是 --> G["Kd = 0<br/>负 Kd 反向放大振荡，clamp"]
    F -- 否 --> H["Kd = Kd_raw"]
    G --> I["返回 true"]
    H --> I
```

### 9.10 `auto_tuner_stability_check()` —— 稳定门：前置合法性 + ζ/ωn/实测振荡 四条件全过才接受

```mermaid
flowchart TD
    A["输入 K,T,Kp,Kd,osc_amp (:350)"] --> B{"K,T 有限?<br/>(:355)"}
    B -- 否 --> Z["拒绝"]
    B -- 是 --> C{"|K|,|T| ≥ 1e-6?<br/>(:356)"}
    C -- 否 --> Z
    C -- 是 --> D{"Kp > 0?<br/>负反馈前提 (:357)"}
    D -- 否 --> Z
    D -- 是 --> E["反推闭环模态 (:358-359)<br/>ωn=√(KpK/T)<br/>ζ=(1+KdK)/(2√(TKpK))"]
    E --> F{"ωn,ζ 有限?<br/>(:360)"}
    F -- 否 --> Z
    F -- 是 --> G{"ζ ≥ 0.6?<br/>阻尼下限 (:361)"}
    G -- 否 --> Z
    G -- 是 --> H{"ωn ≤ 0.5 rad/s?<br/>带宽上限，保护舵机 (:362)"}
    H -- 否 --> Z
    H -- 是 --> I{"osc_amp ≤ 5°?<br/>实测振荡兜底 (:363)"}
    I -- 否 --> Z
    I -- 是 --> J["接受 (:364)"]
```

### 9.11 `oscillation_detector_update()` —— 实测振荡估计：过零结算跨完整周期的峰-峰幅值

```mermaid
flowchart TD
    A["输入带符号误差 e (:204)"] --> B{"符号翻转<br/>过零? (:207)"}
    B -- 否 --> H
    B -- 是 --> C{"结束的是<br/>正半周? (:209)"}
    C -- 是 --> D["归档正峰 last_pos_peak_<br/>重置 max_pos_ (:211-212)"]
    C -- 否 --> E["归档负峰，计算<br/>pp = 正峰 - 负峰 (:215-218)"]
    E --> F{"pp > 当前估计?<br/>(:219)"}
    F -- 是 --> G["amp_ = pp<br/>振荡起立即取大（保守）"]
    F -- 否 --> I["amp_ = 0.9·amp_ + 0.1·pp<br/>振荡消失平滑衰减 (:220)"]
    D --> H["跟踪本半周峰/谷<br/>max_pos_/min_neg_ (:224-225)"]
    G --> H
    I --> H
    H --> J["记录符号 prev_sign_ (:226)"]
```

### 9.12 `auto_tuner_compute_j()` —— 代价计算：当前窗口 ITAE 积分（误差时间加权 + 操舵代价）

```mermaid
flowchart TD
    A["调用 (:371)"] --> B{"窗口空?<br/>(:375-376)"}
    B -- 是 --> C["返回 0"]
    B -- 否 --> D["遍历三个环形缓冲 (:377-381)<br/>J += (t|e| + wU|δ| + wDu|dδ|)·dt<br/>t 逐拍递增（ITAE 时间权重）"]
    D --> E["返回 J"]
```

### 9.13 三个小工具函数

```mermaid
flowchart LR
    subgraph R["auto_tuner_revert() —— 回退：恢复最近过检的基线增益 (:405-408)"]
        R1["Kp ← baseline_kp_<br/>Kd ← baseline_kd_"]
    end
    subgraph RB["auto_tuner_rebase_esc() —— 重锚：清 ESC 全部测量/积分状态 (:414-426)"]
        RB1["grad/hpf/demod/窗口样本/prev_delta_ 清零<br/>保留：基线增益、cur_kp/kd、base_k/t、载波相位"]
    end
    subgraph CU["auto_tuner_clamp_update() —— 限幅：单窗更新 ≤ max(10%|old|, 1e-3) (:394-402)"]
        CU1["maxDelta = max(|old|·0.10, 1e-3)<br/>d 截断到 ±maxDelta<br/>返回 old + d"]
    end
```

### 9.14 函数间调用关系总图

```mermaid
flowchart TD
    subgraph 对外接口
        TICK["auto_tuner_tick()<br/>每拍主入口"]
        EB["auto_tuner_establish_baseline()<br/>一次性建基线"]
        SUS["auto_tuner_suspend()<br/>模式挂起"]
    end
    subgraph 内部机制
        AE["auto_tuner_apply_estimate<br/>辨识评估共享路径"]
        SW["auto_tuner_settle_window<br/>窗末裁决"]
        ACC["auto_tuner_accumulate<br/>样本+解调"]
        ED["auto_tuner_esc_dither<br/>载波注入"]
        ES["auto_tuner_esc_step<br/>梯度+积分"]
        PP["auto_tuner_pole_placement<br/>极点配置"]
        SC["auto_tuner_stability_check<br/>稳定门"]
        RV["auto_tuner_revert<br/>回退"]
        RE["auto_tuner_rebase_esc<br/>重锚"]
        CU["auto_tuner_clamp_update<br/>限幅"]
        CJ["auto_tuner_compute_j<br/>ITAE 代价"]
        OD["oscillation_detector_update<br/>振荡实测"]
    end
    TICK --> AE
    TICK --> ACC
    TICK --> SW
    TICK --> ED
    EB --> AE
    SUS --> RE
    AE --> PP
    AE --> SC
    AE --> RE
    SW --> ES
    SW --> SC
    SW --> RV
    ACC --> OD
    ES --> CJ
    ES --> CU
```
