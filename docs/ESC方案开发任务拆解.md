# ESC 方案开发任务拆解（步骤文档）

> 本文档把 ESC（极值搜索控制）在线调参方案的开发工作拆解为可执行、可验收的任务序列，面向开发排期与分工。每个任务给出**目标、涉及文件、实施要点、验收标准与依赖关系**，配流程图与仿真图说明。
>
> **代码事实来源**：`control/include/auto_tuner.h`（ESC 实现，C99 header-only `static inline`）、`control/include/autopilot_core.h`（集成）、`control/sim/`（仿真器，C99）、`control/tests/test_auto_tuner.cpp`（测试，仍为 C++17 gtest，经 `extern "C"` 包含 C 头文件）。算法原理见 `docs/ESC方案数学推导与算法实现详解.md`，代码逐函数说明见 `docs/ESC代码函数实现流程.md`——本文只回答"按什么顺序做、每步做到什么程度算完"。行号与符号名按 C 移植后的当前代码核对（映射依据见 `control/C语言移植修改记录.md`）。

**目录**

- [1. 目标与范围](#1-目标与范围)
- [2. 总体路线与阶段划分](#2-总体路线与阶段划分)
- [3. 阶段 A：需求基线与仿真环境（T1~T2）](#3-阶段-a需求基线与仿真环境t1t2)
- [4. 阶段 B：核心算法模块开发（T3~T8）](#4-阶段-b核心算法模块开发t3t8)
- [5. 阶段 C：编排与集成（T9~T11）](#5-阶段-c编排与集成t9t11)
- [6. 阶段 D：验证与整定（T12~T14）](#6-阶段-d验证与整定t12t14)
- [7. 阶段 E：交付（T15）](#7-阶段-e交付t15)
- [8. 任务总表与依赖图](#8-任务总表与依赖图)
- [9. 风险与注意事项](#9-风险与注意事项)

---

## 1. 目标与范围

**目标**：在船舶自动舵 PD 控制律之上，交付一套"RLS 辨识 + 极点配置基线 + ESC 在线精调"的自动调参能力，使航向保持代价 $J=\int(t|e|+w_U|\delta|+w_{Du}|\dot\delta|)dt$ 在真实闭环上在线最小化，且全过程满足稳定门约束。

**范围内**：`auto_tuner` 模块（`auto_tuner_t`）全部功能（极点配置、稳定门、振荡检测、ESC 摄动/解调/积分、基线管理、漂移重基线、模式生命周期）、与 `autopilot_core`（`autopilot_core_t`）的集成、仿真验证、单元测试、参数整定。

**范围外**：RLS 辨识器本身（`nomoto_identifier.h`，独立任务线）、PD 控制律、增益调度表（层 1，沿用既有实现）、上位机 UI。

**架构定位**（三层调参，本方案覆盖层 2/层 3）：

![调参架构总览](../assets/tune_overview.png)

---

## 2. 总体路线与阶段划分

开发按"**先有可信基线，再做在线精调；先模块单测，再编排集成；先仿真验证，再参数整定**"的顺序推进：

```mermaid
flowchart LR
    subgraph A["阶段 A：地基"]
        T1["T1 需求与参数基线"]
        T2["T2 仿真环境打通"]
    end
    subgraph B["阶段 B：核心模块"]
        T3["T3 基础设施<br/>环形缓冲/IO 结构"]
        T4["T4 极点配置<br/>auto_tuner_pole_placement"]
        T5["T5 稳定门<br/>auto_tuner_stability_check"]
        T6["T6 振荡检测<br/>oscillation_detector_t"]
        T7["T7 ESC 核心三环<br/>dither/demod/step"]
        T8["T8 安全机制<br/>clamp/revert/rebase"]
    end
    subgraph C["阶段 C：编排集成"]
        T9["T9 基线管理<br/>auto_tuner_apply_estimate"]
        T10["T10 tick 编排<br/>+窗口结算"]
        T11["T11 autopilot_core<br/>集成与生命周期"]
    end
    subgraph D["阶段 D：验证整定"]
        T12["T12 单元测试"]
        T13["T13 仿真场景验证"]
        T14["T14 参数整定"]
    end
    subgraph E["阶段 E：交付"]
        T15["T15 文档与评审"]
    end
    A --> B --> C --> D --> E
    T3 --> T4
    T3 --> T7
    T5 --> T9
    T6 --> T5
```

ESC 闭环的工作原理（即我们要建造的东西）：

![ESC 闭环原理](../assets/esc_loop_cn.png)

---

## 3. 阶段 A：需求基线与仿真环境（T1~T2）

### T1 需求与参数基线冻结

- **目标**：把设计文档 §3.10 的指标落成一张可验收的参数表，作为后续所有任务的对照基准。
- **产出**：
  - `auto_tuner_params_t` 默认值表（字段定义 `auto_tuner.h:99-123`，默认值由 `auto_tuner_default_params()` 按值返回，`auto_tuner.h:236-256`）：极点配置目标 $\zeta=0.85,\omega_n=0.2$、ESC 参数 $a=0.05,\omega=0.05\ \mathrm{rad/s},\eta=0.02,\tau_H=5\,\mathrm{s},\tau_L=10\,\mathrm{s}$、窗口 $T_w=60\,\mathrm{s}$、安全约束 $\zeta_{\min}=0.6,\omega_{n,\max}=0.5,\mathrm{osc}_{\max}=5°$、更新限幅 10%、高速去激活 15 kn；
  - 性能指标定义：ITAE 代价权重 $w_U=0.01,w_{Du}=0.005$；
  - 验收指标：仿真中 ESC 收敛后 $J$ 相比极点配置基线可测下降、增益全程过稳定门。
- **验收标准**：参数表经评审冻结；每一项都能指到代码默认值或文档章节。
- **依赖**：无（入口任务）。

### T2 仿真环境打通

- **目标**：`control/sim/` 能跑通"Nomoto 被控对象 + 扰动 + 场景"的最小闭环，为后续每个模块提供即改即验的手段。
- **涉及文件**：`control/sim/main.c`、`simulator.h`、`nomoto_plant.h`、`disturbances.h`、`scenarios.h`；构建 `cd control/build && cmake .. && make`。
- **实施要点**：先跑固定增益 PD 保向场景，确认航向阶跃响应与舵角曲线合理（基准图如下），再接入辨识器与调参器。
- **验收标准**：固定增益基线仿真出图（阶跃响应无发散）；`ctest` 既有测试全绿。

![阶跃响应基准](../assets/step_response.png)

---

## 4. 阶段 B：核心算法模块开发（T3~T8）

本阶段任务**全部在无编排的状态下独立开发、独立单测**——每个函数都是纯逻辑，不依赖 `auto_tuner_tick()` 也能测。

### T3 基础设施：环形缓冲与 IO 结构

- **目标**：固定容量环形数组（无堆分配，ECU 友好）+ 三个 IO 结构体。
- **涉及文件**：`auto_tuner.h:93-97`（`auto_tuner_ring_buffer_t`）、`:168-189`（clear/push/size/at 操作函数）、`:67-90`（`id_snapshot_t`/`tuner_input_t`/`gain_command_t`）。
- **实施要点**：`auto_tuner_ring_buffer_t` 容量由宏 `AUTO_TUNER_WIN_N` 固定为 3000（60 s / 0.02 s，对应 C++ 时期的 `RingBuffer<double, 3000>`）；`auto_tuner_ring_buffer_push()` 覆盖最旧样本；`auto_tuner_ring_buffer_at()` 按写入顺序访问——ITAE 的时间权重 $t$ 依赖遍历顺序，不能反。
- **验收标准**：满窗环绕写入后遍历顺序正确；无堆分配（静态容量）。

### T4 极点配置 `auto_tuner_pole_placement()`

- **目标**：由 $\hat K,\hat T$ 解析反解 $K_p=\omega_n^2T/K$、$K_d=(2\zeta\omega_nT-1)/K$，作为 ESC 的基线锚点。
- **涉及文件**：`auto_tuner.h:335-345`。
- **实施要点**：前置检查（$K,T$ 有限、$|K|,|T|\ge10^{-6}$）；$K_d$ 负值 clamp 到 0（`auto_tuner.h:343`）；**该函数是全仓库公式唯一定义处**（注意：当前仿真安装调度表是在 `simulator.h` 内联展开同一公式（`:246-247`、`:674-675`），并未调用本函数——`auto_tuner.h:334` 注释已标注"亦应调此处"）。
- **验收标准**：典型船 $K{=}0.2,T{=}8$ 代入结果与手算一致；退化输入（NaN、0、$|K|/|T|<10^{-6}$）返回 false。
- **依赖**：T1（目标 $\zeta,\omega_n$）。

### T5 稳定门 `auto_tuner_stability_check()`

- **目标**：四条件裁决器——前置合法性 + $\zeta\ge0.6$ + $\omega_n\le0.5$ + 实测振荡 $\le5°$。
- **涉及文件**：`auto_tuner.h:350-365`。
- **实施要点**：先写前置检查（NaN 会穿透大小比较，必须显式 `isfinite`）；模态反推公式与 T4 共用同一组 $\hat K,\hat T$；振荡幅值参数化传入，不在函数内持有检测器。
- **验收标准**：构造四组"恰好违反一条"的用例，每组都被拒；全合规输入被接受。
- **依赖**：T4；振荡条件先以桩值传入，T6 完成后接实测。

![稳定门与实用稳定性](../assets/esc_practical_stability.png)

### T6 振荡检测 `oscillation_detector_t`

- **目标**：与模型无关的实测振荡指标，给 T5 的第四条门供数。
- **涉及文件**：`auto_tuner.h:126-133`（结构体，原 `AutoTuner::OscillationDetector` 嵌套类提升为顶层类型）、`:194-231`（`oscillation_detector_reset/init/update/amplitude`）。
- **实施要点**：过零结算、跨完整周期取峰-峰；幅值更新**保守**（起振立即取大、消失 $0.9/0.1$ 平滑衰减）；`oscillation_detector_reset()` 必须同时清历史峰（P11 教训：上一窗口峰值泄漏会污染下一窗）。
- **验收标准**：喂入已知幅值正弦误差，输出幅值收敛到其峰-峰值；直流偏置误差不误报。

### T7 ESC 核心三环：摄动 → 解调 → 积分

**本阶段最关键的 task，也是历史上 bug 最集中的地方（P11 整改区）。**

![ESC 信号链](../assets/esc_chain.png)

- **T7.1 载波注入 `auto_tuner_esc_dither()`**（`auto_tuner.h:466-472`）：每拍 $K_p\times(1+a\sin\varphi)$、$K_d\times(1+a\cos\varphi)$，相位按 $\omega\,dt$ 推进、$2\pi$ 回绕。**每拍执行，不持久化**（只改输出副本）。
- **T7.2 因果解调（`auto_tuner_accumulate()` 的解调支路）**（`auto_tuner.h:435-460`）：每拍成本增量 $c_k$ → 一阶 HPF（系数按**控制周期** $dt$ 算）→ 与同相载波相乘累积。
- **T7.3 窗末结算 `auto_tuner_esc_step()`**（`auto_tuner.h:479-511`）：梯度归一化 $\hat g=2\sum(y\cdot\text{载波})/(aN)$ → LPF（系数按**窗口周期** $T_w$ 算）→ 梯度下降 → 清窗（非重叠窗）。

![解调原理](../assets/esc_math_demod.png)

- **实施要点（P11 血泪教训，写进任务卡）**：
  1. 窗口内增益必须真抖——增益恒定则窗末"梯度"没有因果来源；
  2. HPF 时基是 20 ms、LPF 时基是 60 s，两个滤波器系数不能用同一个采样周期算——旧实现梯度被衰减 2~3 个数量级，调参结果与初值逐位相同；
  3. 双参数用 sin/cos 正交载波同时解调，不要分时轮询。
- **验收标准**：仿真中增益确实从初值移动（回归 P11 的"逐位相同" bug）；凸代价函数上 $K_p,K_d$ 收敛到最优点邻域。
- **依赖**：T3（环形缓冲）、T1（ESC 参数）。

![双参数正交载波](../assets/esc_math_2param.png)

### T8 安全小件：auto_tuner_clamp_update / auto_tuner_revert / auto_tuner_rebase_esc

- **目标**：三根安全绳，函数小但语义精确。
- **涉及文件**：`auto_tuner.h:394-402`（限幅）、`:405-408`（回退）、`:414-426`（重锚）。
- **实施要点**：
  - `auto_tuner_clamp_update`：上限取 $\max(|old|\cdot10\%,\ 10^{-3})$——`old==0` 时纯比例上限会**永久锁死更新**（P11：极点配置把 $K_d$ 钳 0 后 ESC 再也调不动它）；
  - `auto_tuner_rebase_esc`：清梯度/HPF/解调/窗口样本，**但不清载波相位**（避免重锚拍载波突跳）、不清基线；
  - `auto_tuner_revert`：只恢复基线，别的不碰。
- **验收标准**：每个函数对应一个针对性单测（锁死回归、相位连续性、回退正确性）。

---

## 5. 阶段 C：编排与集成（T9~T11）

模块件齐了，本阶段把它们编成"每拍自动运转"的机器。R1 深化的教训：**编排逻辑必须收在 `auto_tuner` 模块内部**（P11/P12/P14 的 bug 全部诞生在旧的外部编排层），所以 T9/T10 直接按内收形态开发，不要再走"core 编排"的回头路。

### T9 基线管理 `auto_tuner_apply_estimate()`

- **目标**：辨识评估共享路径——漂移检查 → 极点配置 → 稳定门 → 建基线/重锚（`auto_tuner.h:516-548`）。
- **实施要点**：P12 漂移策略——$|\Delta K|,|\Delta T|$ 在 25% 阈值内（分母带下限宏 `AUTO_TUNER_REBASELINE_K_FLOOR=0.05`/`AUTO_TUNER_REBASELINE_T_FLOOR=1.0`）交给 ESC 自治，不动基线；重基线时必须 `auto_tuner_rebase_esc()` + 窗口节拍清零（陈旧梯度不得施加到新基线）。
- **验收标准**：漂移 24% 不动基线、26% 触发重基线且梯度积分器归零。
- **依赖**：T4、T5、T8。

### T10 `auto_tuner_tick()` 编排与窗口结算 `auto_tuner_settle_window()`

- **目标**：每拍七步主流程（速度门控 → 调度跟随 → 辨识评估 → 样本累积 → 窗口结算 → 载波注入 → 返回），见 `auto_tuner.h:574-617`。
- **实施要点**：
  - **增益所有权**（P12）：基线建立后 `cur_kp_/cur_kd_` 归 ESC 拥有，不再跟随调度表每拍刷新——否则 ESC 每拍的调整被调度表覆盖；
  - **振荡门控**（P12）：参考变化后 30 s 内不喂振荡检测（机动期间的误差摆动是指令响应）；
  - **窗末裁决**（`auto_tuner_settle_window`，`auto_tuner.h:552-566`）：ESC 步进后必须过稳定门才持久化，不过门 `auto_tuner_revert()` 回退。

![tick 每拍流程](../assets/tick_flow.png)

- **验收标准**：基线建立前后增益来源切换正确；构造稳定门必失败场景，增益回退到基线。
- **依赖**：T6~T9。

### T11 autopilot_core 集成与模式生命周期

- **目标**：`autopilot_core_t` 回归"状态机 + 转发"，每拍闭环五步（`autopilot_core_step()`，`autopilot_core.h:208-265`）；模式切换与辨识试验两个钩子接对。
- **涉及文件**：`autopilot_core.h:158`（AP_MODE_MANUAL/AP_MODE_HOLD → `auto_tuner_suspend()`）、`:127`（每拍 `auto_tuner_tick()`）、`:147`（试验收官 `auto_tuner_establish_baseline()`）。
- **实施要点**：`auto_tuner_suspend()` 清测量状态但**保留基线**（手动操舵期间的旧测量不得混入下一窗口）；`auto_tuner_establish_baseline()` 以 osc=0 传入、由 ζ/ωn 代数条件把关（机动刚结束振荡测量无效）。
- **验收标准**：模式 AUTO→MANUAL→AUTO 往返后窗口无脏数据；Z 形试验收官成功建基线，失败保持原增益。

![调参器生命周期](../assets/tuner_lifecycle.png)

---

## 6. 阶段 D：验证与整定（T12~T14）

### T12 单元测试

- **目标**：`control/tests/test_auto_tuner.cpp` 覆盖全部关键行为（测试本身仍为 C++17 gtest，经 `extern "C"` 包含 C 头文件）。
- **必含用例**：极点配置正/退化输入；稳定门四条件逐条违反；振荡检测幅值收敛；ESC 收敛性（凸代价上增益移动方向正确）；`auto_tuner_clamp_update` 锁死回归；漂移重基线阈值边界；`auto_tuner_suspend` 状态清理；基线所有权（调度表不再覆盖）。
- **验收标准**：`cd control/build && ctest` 全绿；P11/P12/P14 的每个历史 bug 有对应回归用例。
- **依赖**：T4~T11。

### T13 仿真场景验证

- **目标**：在 `control/sim/scenarios.h` 的场景矩阵上验证端到端效果：不同船型（$K,T$ 组合）× 海况（扰动）× 工况（保向/改向）。
- **看点（对照下图形态验收）**：
  - 载波确实叠加在增益上（dither 图）；
  - $K_p,K_d$ 从极点配置基线出发向更优区域移动并收敛（gains 图）；
  - $J$ 相对基线可测下降（overview 图）；
  - 全程无稳定门触发后的发散、回退机制可演示。

![ESC 载波扰动](../assets/esc_sim_dither.png)

![ESC 增益收敛](../assets/esc_sim_gains.png)

- **验收标准**：每个场景出图归档；收敛性、稳定性、回退演示三项结论写入验证记录。
- **依赖**：T12。

### T14 参数整定

- **目标**：六个 ESC 参数（$a,\omega,\eta,\tau_H,\tau_L,T_w$）在仿真中寻一组稳健默认值，并给出整定指导。
- **实施要点**：满足时间尺度分离（载波周期 ≈126 s 远慢于闭环；注意默认参数组每窗仅覆盖约 0.48 个载波周期、不足半个，整定新参数组时应按推导文档 §7.1 的顺序配套——先定 $T_w$，再取 $\omega=2\pi n/T_w$ 使窗口覆盖整数个载波周期）；梯度噪声与收敛速度用 $\eta,\tau_L$ 权衡；诚实记录已知张力（默认参数组的结构性张力见推导文档第 7 章）。

![时间尺度分离](../assets/esc_math_timescale.png)

- **验收标准**：整定记录（每组参数对应的收敛曲线）；默认参数在所有 T13 场景下过稳定门。
- **依赖**：T13。

---

## 7. 阶段 E：交付（T15）

### T15 文档与评审

- **目标**：三件套文档与代码同步定稿：
  1. 数学推导（`docs/ESC方案数学推导与算法实现详解.md`）；
  2. 代码函数实现流程（`docs/ESC代码函数实现流程.md`）；
  3. 本文档（任务拆解，追溯"每个函数是哪个任务造的"）。
- **验收标准**：文档中行号引用与代码当前版本一致；评审通过；`graphify-out/` 增量更新（`/graphify . --update`）。
- **依赖**：T14。

![ESC 在线调参演示](../assets/esc_demo.png)

---

## 8. 任务总表与依赖图

| 编号 | 任务 | 主要产出 | 关键文件 | 依赖 | 建议量级 |
|---|---|---|---|---|---|
| T1 | 需求与参数基线 | 冻结参数表 | 设计文档 §3.10 | — | 0.5 d |
| T2 | 仿真环境打通 | 基线仿真出图 | `control/sim/` | — | 1 d |
| T3 | 基础设施 | 环形缓冲 + IO 结构 | `auto_tuner.h:93-97`、`:168-189`、`:67-90` | T1 | 0.5 d |
| T4 | 极点配置 | `auto_tuner_pole_placement` | `auto_tuner.h:335-345` | T1 | 0.5 d |
| T5 | 稳定门 | `auto_tuner_stability_check` | `auto_tuner.h:350-365` | T4 | 1 d |
| T6 | 振荡检测 | `oscillation_detector_t` | `auto_tuner.h:126-133`、`:194-231` | — | 1 d |
| T7 | ESC 核心三环 | dither/demod/step | `auto_tuner.h:435-511` | T1, T3 | 3 d |
| T8 | 安全小件 | clamp/revert/rebase | `auto_tuner.h:394-426` | T1 | 0.5 d |
| T9 | 基线管理 | `auto_tuner_apply_estimate` | `auto_tuner.h:516-548` | T4, T5, T8 | 1 d |
| T10 | tick 编排 | `auto_tuner_tick` + `auto_tuner_settle_window` | `auto_tuner.h:574-617` | T6~T9 | 2 d |
| T11 | Core 集成 | 模式钩子 + 转发 | `autopilot_core.h` | T10 | 1 d |
| T12 | 单元测试 | 回归用例集 | `tests/test_auto_tuner.cpp` | T4~T11 | 2 d |
| T13 | 仿真验证 | 场景矩阵出图 | `control/sim/` | T12 | 2 d |
| T14 | 参数整定 | 整定记录 | `auto_tuner_params_t` | T13 | 2 d |
| T15 | 文档评审 | 三件套定稿 | `docs/` | T14 | 1 d |

```mermaid
flowchart TD
    T1 --> T3 --> T7
    T1 --> T4 --> T5 --> T9
    T6 --> T10
    T8 --> T9
    T7 --> T10
    T9 --> T10 --> T11 --> T12 --> T13 --> T14 --> T15
    T2 --> T13
```

**关键路径**：T1 → T3 → T7 → T10 → T11 → T12 → T13 → T14 → T15（ESC 核心三环与编排是工期与风险的集中点，合计约 5 d）。

**并行机会**：T2（仿真）与 T3~T8（模块）可并行；T6（振荡检测）与 T4/T5 可并行；T12 的用例骨架可在 T7 完成前先写。

---

## 9. 风险与注意事项

1. **P11 类回归（最高危）**：滤波器时基错误、窗口内增益恒定——症状是"调参结果与初值逐位相同"。T7 验收必须显式检查增益确实移动，T12 必须有对应回归用例。
2. **编排外置**：历史上 bug 集中在 core 侧的编排层。T9~T11 坚持编排内收原则，新增需求优先改 `auto_tuner` 模块内部，不在调用方加状态。
3. **增益所有权**：基线建立后任何"每拍用调度表刷新增益"的改动都会静默抵消 ESC 调整，代码评审时专门盯这一点。
4. **稳定门是唯一裁决者**：任何旁路 `auto_tuner_stability_check` 的增益写入路径（调试接口、标定工具）都视为缺陷。
5. **参数整定的诚实性**：ESC 只有局部收敛保证，$J$ 下降幅度以仿真实测为准，不在文档中写超出证据的指标（推导文档第 7 章的已知限制保持同步更新）。
