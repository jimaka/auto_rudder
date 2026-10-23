# 05 本仓库资产盘点：仿真内核 / 可视化工具链 / 结果产物 / 既有调研

> 调研方式：纯仓库内部调研（graphify 查询 + 源码/文档直读 + 产物图像查看），未联网。
> 用途：为《船舶MMG模型仿真可视化与模型精度优化方案调研报告》"本项目实践"一节提供素材。
> 盘点日期：2026-10-22。所有结论均标注仓库内出处（文件:行号）。

## 0. 关键判断（写报告前必读）

1. **本仓库当前仿真内核不是 3-DOF MMG，而是 Nomoto 一阶模型 $T\dot r + r = K\delta$（K/T 两参数）叠加舵机一阶惯性**。全仓库 C 代码与 `control/*.md` 中无 MMG 实现；"MMG" 仅出现在 `docs/ship_energy_research/`（作为 MPC 目标方案）与 `docs/adaptive_autopilot_research/`（引用文献）中。报告应把本仓库定位为"Nomoto 阶段的完整工程基线"，其工具链、验证矩阵、辨识数据链是升级到 MMG 仿真的可直接复用资产。
2. 该判断在仓库既有调研中已被明确表述："**Nomoto 辨识是 MMG-MPC 的前置能力**——先交付 PD 基线并跑通辨识数据链，再把同一数据链升级为 MMG 导数辨识"（`docs/ship_energy_research/make_ppt.py:234,252` 及演说词文档 §第 8/9 页脚本）。
3. 仓库产物规模：C99 header-only 控制内核（`control/include/` 9 个头文件）+ `ar_sim` 仿真器 + Python 可视化链 + 单文件 Web 调试 UI；单元测试 111 用例 + ctest 仿真冒烟；`sim_results/` 实测盘点为 **14 CSV + 22 PNG + 13 GIF**（任务书估计的"16 PNG"已过时，实际多出 6 张机动 polar 图与 3 张 tune 收敛图中的增量）。

---

## 1. 仿真内核（control/sim/）盘点

### 1.1 被控对象模型结构（`control/sim/nomoto_plant.h`）

连续方程（开发文档 §10.2，与代码逐行对应）：

$$
\dot r = \frac{K\delta_{\text{act}} - r}{T},\qquad
\dot\delta_{\text{act}} = \mathrm{clip}\!\left(\frac{\delta_{\text{cmd}} - \delta_{\text{act}}}{\tau_s},\ \pm\dot\delta_{\max}\right),\qquad
\dot\psi = r
$$

- **状态量（3 个）**：`r_` 转首率 (deg/s)、`psi_` 航向 (deg)、`delta_act_` 实际舵角 (deg)（`nomoto_plant.h:24-26`）。
- **模型参数**：K 旋回性指数 (1/s) 默认 0.2；T 追随性指数 (s) 默认 8.0；舵机时间常数 τ_s = 0.3 s；舵速限幅 10°/s；舵角限幅 ±35°（`nomoto_plant.h:18-22,31-40`）。
- **积分方式**：显式欧拉，固定步长 `dt = 0.02 s`（50 Hz 闭环，与控制器同节拍，`simulator.h:158,177`）；航向每拍归一化到 $(-180,180]$（`nomoto_plant.h:64-65`）。
- **舵机模型**：一阶惯性 + 舵速物理限幅 + 舵角限幅（`nomoto_plant.h:52-57`）——这是 MMG 舵机环节常用的简化等价形式。

### 1.2 扰动与量测噪声模型（`control/sim/disturbances.h`）

| 分量 | 模型 | 海况 1 基准幅值 | 出处 |
|---|---|---|---|
| 恒值风致力矩 | 等效舵角常值 | 2.0° | `disturbances.h:25,40` |
| 波浪 | 0.1 Hz 正弦等效舵角 $A\sin(\omega t+\phi)$ | 1.0° | `disturbances.h:26-27,42` |
| 航向量测噪声 | 均匀分布（LCG 伪随机，seed=12345，可复现） | ±0.2° | `disturbances.h:28,43` |
| 转首率量测噪声 | 均匀分布 | ±0.1°/s | `disturbances.h:29,44` |

海况因子映射：sea 0/1/2/3 → ×0/×1/×2/×3（`disturbances.h:54-59`）。扰动以"等效扰动舵角"叠加进 Nomoto 输入：$\delta_{\text{eff}}=\delta_{\text{act}}+\delta_{\text{disturb}}$（`nomoto_plant.h:60`）。

### 1.3 参数来源

- 船参 K/T **不来自任何辨识结果文件**，而是场景内硬编码的三组代表值：典型 typical (K=0.2, T=8)、快船 fast (K=0.5, T=3)、慢船 slow (K=0.1, T=20)（`scenarios.h:88-90`；`main.c:373-378` 验证矩阵同值）。
- 命令行 `--K/--T/--speed/--sea` 可覆盖；入口有极点配置可行性门槛 $K_p=\omega_n^2T/K>0$、$K_d=(2\zeta\omega_nT-1)/K\ge 0$（`main.c:82-86`，ζ=0.85、ωn=0.25）。
- 根目录 `tune.csv` / `sim_results/tune.csv` 是 **`ar_sim --tune` 的输出产物**（辨识/增益收敛轨迹），不是参数输入源。注意两者格式不同：根目录 `tune.csv` 为旧版 19 列；`sim_results/tune.csv` 为新版 35 列（含 `KpCenter/KdCenter/Khat/That/Jwindow/gradKp/gradKd/settledWindows/...`，列定义见 `simulator.h:1001-1005`）。

### 1.4 仿真场景：ar_sim 的七种运行形态（`control/sim/main.c`）

| 形态 | 功能 | 默认时长 | 关键 PASS 判据 | 出处 |
|---|---|---|---|---|
| `--all` / `--scenario` | 30° 阶跃默认矩阵（typical/fast/slow 三船参） | 120~180 s | 超调 ≤10%、5% 调节时间 ≤30 s、ess 1σ ≤1°、偏置 ≤1°、操舵频次 ≤6 次/min | `simulator.h:298-299` |
| `--validate` | 4 工况全验证矩阵 + 单拍耗时测量（内置矩阵，拒绝参数覆盖） | 120 s | 上述指标 + 单拍 < 5000 μs（50 Hz 周期 20 ms 的 4 倍余量） | `simulator.h:1339-1342` |
| `--ident` | RLS 闭环辨识：±20° 舵激励 Z 形 | 120 s | valid 且 \|K̂−K\|<0.05、\|T̂−T\|<2.0 | `main.c:226` |
| `--trial` | P14 自动 Z 形辨识试验：失谐冷启动 (Kp=1.0/Kd=0.5) → 辨识 → 自动极点配置应用 | 300 s | 收官 applied 且 K/T 误差 ≤25% | `main.c:251-260` |
| `--esc` | ESC 长期：Z 形 ±40° 参考 → RLS 收敛 → 基线建立 → ESC 窗口寻优 | 480 s | 辨识 valid + 基线建立 + K̂/T̂ 相对误差 ≤25% + 数值有界 | `simulator.h:684-688` |
| `--tune` | 全链路收敛试验（记录最丰富：K̂/T̂、去载波增益、窗口 J、梯度快照） | 1200 s | 基线后 ≥4 窗、末 3 窗 J 散布 ≤10%、末窗 J ≤ 首窗 ×1.02、K̂/T̂ 偏差 ≤25% | `simulator.h:961-979` |
| `--maneuver <name>` | 六机动形态：williamson / uturn / zigzag / circles / cloverleaf / search | 300~480 s | 序列真实执行完毕 + maxRudder ≤36°（限幅含余量） | `main.c:427-444` |

- 退出码语义：0=PASS，1=FAIL（性能不达标），2=INVALID（用法/试验未有效执行），3=IO 错误（`main.c:40`）。
- 激励设计要点（对 MMG 仿真激励设计有直接借鉴价值）：Z 形参考翻转周期自适应取 $\text{legSec}=\max(4T,\ 4/(\zeta\omega_n))$，保证每段航向基本到达参考值，否则 RLS 只观测到初始瞬态导致 K̂/T̂ 系统性偏大（`simulator.h:196-203,782-785`）；ESC 评估窗口取 2 个完整 zigzag 周期使激励基频与载波正交、载波每窗恰一整周期避免频谱泄漏（`simulator.h:593-611`）。
- 工程形态：C99 header-only（全 `static inline`），`ar_sim` 由 `control/sim/CMakeLists.txt` 构建；ctest 注册 `sim_all/sim_validate/sim_ident/sim_esc/sim_trial/sim_maneuver_zigzag` 冒烟与 `sim_regressions` 回归（`control/sim/CMakeLists.txt:24-36`）；另有 `test_simulation_metrics.c`、`test_simulator_regressions.c` 两个仿真层测试夹具。

### 1.5 六机动预置序列参数（`main.c:427-441`，MMG 操纵性仿真标准工况的雏形）

| 机动 | 序列参数 | 默认时长 | 备注 |
|---|---|---|---|
| williamson | ψ0=0°，dMax=25° | 300 s | 威廉逊掉头（人员落水搜救） |
| uturn | ψ0=0°，方向强制右，dMax=25° | 300 s | U 形回转 |
| zigzag | ψ0=0°，±10° 舵 / ±15° 换舷航向，3 循环，不回起点 | 300 s | 兼作辨识激励（§7.4.3） |
| circles | 15° 恒舵角，累计转首 360° | 300 s | 定常回转 |
| cloverleaf | 4×(270° 回转 + 直航)，直航段 tLeg=max(20 s, 2.5T)，dMax=20° | 480 s | 慢船直航段随 T 缩放消超调 |
| search | 边长递增方形搜索（20° 舵，4 循环） | 360 s | 开环搜救形态 |

完成判据：序列器 done() 或已进入末段保持段，且全程数值有限；另有 maxRudder ≤36° 的限幅生效检查（`simulator.h:1135-1147`）。这套序列框架（Leg 状态机 + 三类触发）可直接承载 MMG 模型下的 IMO 标准操纵性试验（10°/10°、20°/20° Z 形与 35° 回转）数值复现。

### 1.6 单元与仿真测试体系（开发文档 §10.1）

9 个测试文件共 **111 个 gtest 用例**（C++17 gtest 经 `extern "C"` 包含 C 头文件），Release + ASAN 双工具链全绿，准出要求行覆盖率 ≥90%：angle_utils 7、pd_controller 12、gain_schedule 14、nomoto_identifier 9（含任意调用率自降频收敛）、auto_tuner 17（含 ESC 闭环收敛/回退/重锚）、maneuver_sequencer 14、param_store 7、autopilot_core 17、tuner_debug_api 14（含"经 API 的 tick 与在线路径逐位一致"）。仿真层另有 ctest 冒烟矩阵与指标夹具回归——形成"单测 → 闭环仿真 → HIL → 海试"的 V 模型右侧四级验证链（§10.1–§10.4）。

---

## 2. 可视化工具链盘点

### 2.1 离线绘图三件套（`control/tools/`，用法见 `control/tools/README.md`）

| 工具 | 输入 | 输出 | 要点 |
|---|---|---|---|
| `plot_sim.py` | ar_sim CSV | PNG/PDF/SVG | 五子图（航向ψ与参考 / 舵指令与实际舵角含±35°限幅线 / 转首率 r / 航向误差 e / 增益 Kp·Kd 双 y 轴），模式切换绿色点划竖线；`--polar` 追加极坐标机动轨迹（θ=航向、r=累计转首角，0° 朝北顺时针）；`--grid` 多文件平铺；`--metrics` 打印指标表 |
| `plot_convergence.py` | `--tune` CSV | 三张图：`tune_rls.png`（K̂/T̂ 收敛）、`tune_esc.png`（ESC 增益/J）、`tune_overview.png`（全链路概览） | 需 `--trueK/--trueT` 标注真值虚线 |
| `animate_sim.py` | CSV | MP4（需 ffmpeg）/GIF | 左多子图 + 右可选极坐标；`--fps/--speed/--polar` |

一键脚本：`gen_all_videos.sh`（全部场景 CSV+MP4）；`gen_maneuver_matrix.sh` 生成 **3 船型 × 6 机动 × 2 干扰 = 36 个工况视频**矩阵（`README.md:289-303`）。

### 2.2 ESC/调参专用监测

- `esc_monitor.py`：六联图（currentJ / lastJ / gradKp / gradKd / Kp 中心+实际 / Kd 中心+实际），支持 CSV 离线、`--follow` 实时跟随、无 GUI 出图；只读不发控制命令；列名兼容层接受 `t/time/timestamp`、`curKp/KpCenter` 等多别名（`README.md:45-135`）。遥测 `freezeReason` 编码：0 无冻结、1 无基线、2 高速、3 挂起、4 无有效模型、5 扰动包络不合格、6 中心增益不安全、7 无效输入、8 配置关闭扰动（`README.md:127-128`）——可视作"模型质量门"在监测面上的投影。
- `tuner_debug_monitor.py` + `ar_tuner_debug` CLI：把 `auto_tuner_t` 每个功能摊平为逐行命令（pole/check/baseline/dither/accum/step/settle/status/tick/force*），key=value 输出便于脚本解析；`tuner_debug_accept.py` 驱动 9 组 49 项断言可接 CI（`README.md:305-360`）。force* 系列旁路稳定门，仅限受控调试。

### 2.3 Web 调试 UI（`control/ui/debug_ui.html` + README）

- 单文件 Web 应用（HTML+CSS+JS，零第三方依赖），浏览器直接打开；双模式：内置仿真器独立运行 / WebSocket 对接真实 ECU（默认 `ws://localhost:8080`）（`control/ui/README.md:1-19`）。
- 布局：左参数面板 4 标签（PD / 调度 / 辨识 / 优化，与 `pd_controller.h`、`gain_schedule.h`、`nomoto_identifier.h`、`auto_tuner.h` 一一对应），中部三路 Canvas 实时曲线（航向 / 舵角 / 误差+转向率），右侧状态（K̂/T̂/J/ζ̂/ω̂n）+ 7 个机动触发 + 参数存储（版本+CRC）。
- **内置仿真器同样是 Nomoto 一阶**：$T\dot r+r=K\delta$，默认 K=0.18、T=8.5，舵角一阶滞后 0.5 s，50 Hz（`README.md:190-205`）——与 C 内核同族，方便"先在浏览器里定性、再在 ar_sim 里定量"。
- **WebSocket 协议 scope**（UI→ECU 主动配置 `set_params`）：`pd`（PD 全参）、`sched`（增益调度表）、`id`（辨识器参数）、`tuner`（自动优化参数）、`store`（参数存储集含 version/crc）、`mode`（模式+航向目标）；ECU→UI：`sensor` 遥测上报、`params_ack` 参数确认（含 accepted 布尔）、`status` 故障上报（`README.md:90-150`）。
- 数据导出：CSV（index,heading,headingRef,rudder,rudderCmd,error,rate）与 JSON（meta+params+data），文件名带时间戳；回归测试 `node --test control/ui/tests/test_debug_ui.cjs`。

---

### 2.4 数据接口格式（可视化链的"公约数"，MMG 升级时建议保留）

- **通用场景 CSV**（11 列，`simulator.h:422`）：`index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode`；50 Hz 全量记录，17 位有效数字保证回归可复现。
- **tune 收敛 CSV**（35 列，`simulator.h:1001-1005`）：在通用列基础上追加 `KpCenter/KdCenter`（去载波持久增益）、`Khat/That/identValid/baseline`、`Jwindow/winIndex/settle`（结算事件行标记）、`currentJ/lastJ/gradKp/gradKd/hpfY/escPhase/enabled`、窗口计数器（`settled/accepted/revertedWindows`、`lastWindowSec/Samples`）、`escActive/freezeReason`；1 Hz 采样行 + 结算事件行混排。
- **UI 导出 CSV/JSON**：`index,heading,headingRef,rudder,rudderCmd,error,rate` + JSON 元信息（dt/mode/params 快照），供岸基离线分析（`control/ui/README.md:257-296`）。
- 这套"状态量 + 指令/实际执行器 + 辨识估计 + 调参遥测"的分层列设计，平移到 MMG 时只需在状态列中增补 u/v 与桨舵分量，绘图工具的分面子图结构不变。

---

## 3. sim_results/ 产物清单（实测盘点）

**实际数量：14 CSV + 22 PNG + 13 GIF**（任务书"16 PNG"为旧快照）。CSV 行数与仿真时长/记录节拍严格对应（如 esc.csv 24001 行 = 480 s × 50 Hz + 表头；tune.csv 1209 行 = 1200 s × 1 Hz + 表头 + 结算事件行）。

| 文件组 | 文件 | 物理含义 |
|---|---|---|
| 阶跃响应 | `step_typical/fast/slow[_dist].{csv,png,gif}`（4×3） | 30° 航向阶跃闭环响应，三档船参；`_dist` 为海况 1 风+浪+噪声工况 |
| 辨识 | `ident.{csv,png,gif}` | RLS 闭环辨识场景（Z 形激励 ±20°） |
| ESC | `esc.{csv,png,gif}` | ESC 长期增益整定（480 s） |
| 辨识试验 | `trial.{csv,png,gif}` | P14 自动 Z 形辨识试验全程 |
| 调参收敛 | `tune.csv` + `tune_rls.png`、`tune_esc.png`、`tune_overview.png` | `--tune` 全链路（RLS→极点配置→ESC）收敛轨迹三图（plot_convergence.py 产物，无 GIF） |
| 六机动 | `maneuver_{williamson,uturn,zigzag,circles,cloverleaf,search}.{csv,png,gif}` + `_polar.png`（6×4） | 六机动形态时间序列 + 极坐标轨迹 |

### 重点图像内容描述（已逐一查看原图）

- **`step_typical.png`**：典型船参 30° 阶跃。航向约 30 s 内无超调爬到 30°；舵指令在 t≈12–18 s 触及限幅后回零附近小幅修正；转首率峰值 ≈3.1°/s；误差单调衰减；增益恒定为极点配置值 Kp=2.5、Kd=12（由 K=0.2/T=8、ζ=0.85/ωn=0.25 算得）。是"Nomoto 内核 + PD 极点配置基线性能"的标准展示图。
- **`maneuver_zigzag.png`**：Z 形机动（±10° 舵 / 航向越过 ±15° 换舷，3 循环后回零保持）。航向呈 3 个完整摆荡（峰值约 ±22°），t≈135 s（绿色竖线）处序列结束切回 AUTO_HEADING，增益由 1.0/0.5（试验初值）跳变为调度表值 2.5/12，航向收敛回 0°。可见舵角平台 ±10° 与 ±35° 限幅虚线的对比。
- **`maneuver_circles_polar.png`**：15° 恒舵角 360° 回转的极坐标图（θ=航向，r=累计转首角）。轨迹从圆心（绿点）螺旋展开约两圈至外圈（红点，累计转首 ≈740°，即 360° 回转 + 进入段超调），直观展示定常回转的角动量累积过程。
- **`tune_rls.png`**：`--tune` 1200 s 中 K̂/T̂ 收敛曲线。K̂ 从 0 出发经约 400 s 收敛到真值 0.2 红虚线附近；T̂ 经初期负值毛刺后单调爬升至真值 8 s；绿竖线标注"基线建立"时刻（t≈20 s 后）。可直接引用为"RLS 在线辨识收敛性"证据图。
- **`esc.png`**：ESC 长期场景 480 s。参考为 ±40°（基线建立后 ±15°）Z 形；航向持续跟踪；舵指令周期性触及 ±35° 限幅；底部增益子图可见 t≈20 s 前为失谐初值、随后极点配置基线接管（阶跃），之后 Kp/Kd 在载波扰动下缓慢漂移寻优。展示"辨识→基线→ESC"三阶段时间线。

---

## 4. docs/ 既有相关调研盘点

| 目录 | 核心文档 | 覆盖内容 | 可被新报告引用的结论 |
|---|---|---|---|
| `adaptive_autopilot_research/` | 《自动舵自适应算法调研与最大海况适应性分析.md》（2480 行 + 15 个 sections 分章 + 28 张图） | MRAC（MIT/Lyapunov/Van Amerongen）、STR/最小方差/LQG、自适应 PID 与增益调度（含 K/T 航速标度律解析推导）、模糊（含 2025 年 MMG+ANFIS 文献）、神经网络、L1/自适应滑模、强化学习、最大海况适应性、航迹舵、舵减摇、自适应 MPC、V&V 方法、产品专利 | 每章末尾均有"与本项目（PD+增益调度+ESC）方案的关联与借鉴"节；K/T 航速标度律 $K=K' (U/L)$ 推导可直接引用；海况-适应性分析（第 8 章）有浪级谱图 |
| `auto_tuning/` | 《自动调参流程图文详解》《辨识流程原理推导与工作流程》《自动调参测试用例》 | 三层调参架构（辨识→极点配置→ESC）图解、Nomoto 后向欧拉离散回归化推导、RLS 全推导（遗忘因子/归一化）、工程化（自降频/激励门/坏数据防御/物理合理性）、ESC 摄动梯度推导、收敛性仿真数据 | "可辨识性：为什么 T 依赖瞬态"（§3.2）直接支撑模型精度议题；P11 整改教训（激励不足→有偏辨识）是精度工程化的典型案例 |
| `ship_energy_research/` | 《MPC与船舶节能算法调研文档.md》（322 行 + PPT + 演说词） | MPC vs PD/PID 部署对比（控制效果/调试难度/实时性/稳定性）、节能算法综述（减速航行/纵倾/气象航线/EMS/舵减阻）、工业部署案例 | **MMG 在本仓库的主要落点**：图 7"PD(Nomoto) vs MPC(MMG) 辨识流程对比"与 9 维对比表（模型/参数个数/激励/数据来源等）；结论"PD/PID 打底保证可靠性，MPC 作为性能增强层"；引用 Yasukawa & Yoshimura 2015（MMG 标准方法）与 arXiv:2312.04224（MMG 实船数据参数微调） |
| `esc_parameter_reduction/` | README + figures（4+6 组 PNG/SVG）+ implementation/ | ESC 减参设计提案的配图与实施阶段计划：**纯设计提案，未实现**（主文档在 docs/ 根：《ESC减参方案设计文档.md》，状态自称"设计提案，尚未实现与闭环验证"） | "现场主要调 3 项（学习速度/带宽探索幅度/舵机活动权重）、内部参数自动配套"的单变量 ESC 思路；REF/B0-B3 对照试验设计可借鉴为 MMG 精度验证的对照组设计 |

另：docs/ 根下还有 ESC 系列（滤波器设计/梯度计算/数学推导/方案原理）、RLS 方案推导（md+docx+飞书版）、`esc_paper_zh/`（ESC 综述中文翻译与导读）、`architecture/`（全函数索引 + 调用图）、`project_overview/`（工程分析）可作背景材料。

---

## 5. 《control/控制算法开发文档.md》模型/精度相关章节要点

- **§1.5 设计输入（关键指标表）**：控制周期 20 ms；航向精度静水 ±1.0° / 2 级海况 ±2.0°（1σ）；阶跃超调 ≤10%；5% 调节时间 ≤30 s；操舵频次 ≤6 次/min；ζ ≥0.7（监控下限 0.6）；ωn ≤0.5 rad/s；舵角/舵速限幅 ±35°、10°/s；**辨识拟合残差 RMS < 5%·r_max**——这是仓库中唯一直接规定"模型精度"量化门槛的条目。
- **§5 Nomoto 模型辨识**：后向欧拉离散把 $T\dot r+r=K\delta$ 化为线性回归 $\phi_k=[\delta_k,\ -(r_k-r_{k-1})/\Delta t]^T,\ y_k=r_k,\ \theta=[K,T]^T$——K、T 同时线性出现，离线 LS 与在线 RLS 共用回归量构造；两条辨识路线（海试 Z 形 ±10°/10° 3~5 循环离线 LS vs 在线 RLS λ=0.98）各有验收门槛（残差 RMS<5%·r_max / 收敛误差 <5%）；激励门 |δ|>3° 且 (|r|>0.5°/s 或 |dr|>0.2°/s²) 是防协方差爆炸的"生命线"；物理合理性门限 K∈(0,2]、T∈[1,60]（P6 已实装）。
- **§10.2 闭环仿真验证矩阵**：7 个验证项含"RLS+极点配置闭环：从偏差 50% 的初始 K/T 出发 10 min 内恢复设计指标"与"ESC 长期运行 2 h 仿真 J 无发散"——模型精度与调参鲁棒性的集成判据。
- **§10.5 已知实现差距清单（P1–P10，截至文档已全部关闭）**：其中与模型/精度直接相关的 P3（辨识 1 s 节拍 vs 50 Hz 差分信噪比，R1 自降频根治）、P6（辨识物理范围检查）是"精度问题工程化闭环"的现成案例写法。
- **§10.3/§10.4**：HIL（实时性 <2 ms、ECU/PC 偏差 <0.01°）与海试 4 日日程（D1 Z 形试验+K/T 辨识 → D4 降级/Search）——仿真到实船的 V 模型右移路径。
- 追溯矩阵（§1.6）把设计文档 §3.4 Nomoto 模型 → §5.2 → `nomoto_identifier.h` → M2 逐条挂钩，可直接改写成报告的"需求-实现追溯"范式。

---

## 6. 对调研报告"本项目实践"节的建议取用（Top 结论）

1. 本仓库已交付一条 **Nomoto 级"仿真内核（50 Hz 欧拉 + 舵机 + 扰动）→ 七形态场景验证 → CSV → 三套可视化（静态图/收敛图/动画）→ Web 实时调参 UI"** 的完整链路，是 MMG 仿真可视化方案的直接脚手架——换植物模型（nomoto_plant.h → MMG 三自由度模块）即可复用其余全部环节。
2. 激励-精度耦合的量化经验已固化在代码与文档中：Z 形翻转周期 $\ge\max(4T,\,4/(\zeta\omega_n))$、激励门 |δ|>3°/|r|>0.5°/s、辨识节拍 1 s，否则 K̂/T̂ 系统性偏大——对 MMG 水动力导数辨识的激励设计有方法论借鉴价值。
3. 模型精度在工程中已有量化判据体系：辨识残差 RMS<5%·r_max、K̂/T̂ 相对真值 ≤25%（esc/tune PASS 门槛）、<5%（--ident 严格门槛）、物理合理域 K∈(0,2]/T∈[1,60]。
4. sim_results 产物（14+22+13）构成现成的"场景-结果"图库；tune_rls.png / tune_overview.png / maneuver_*_polar.png 可直接作为报告插图。
5. 既有调研中 MMG 仅作为 MPC 目标方案出现（ship_energy_research 的 9 维对比表 + "Nomoto 辨识是 MMG-MPC 前置能力"判断），本报告可顺势把仓库实践定位为该升级路径的实证起点。

---

## 参考来源（仓库内文件）

1. control/sim/nomoto_plant.h — Nomoto 被控对象 + 舵机模型（路径：`control/sim/nomoto_plant.h`）
2. control/sim/disturbances.h — 风/浪/噪声扰动模型（`control/sim/disturbances.h`）
3. control/sim/simulator.h — 50 Hz 闭环 runner 与各场景实现/判据（`control/sim/simulator.h`）
4. control/sim/main.c — ar_sim CLI 七形态与退出码（`control/sim/main.c`）
5. control/sim/scenarios.h — 默认验证矩阵三船参（`control/sim/scenarios.h`）
6. control/sim/CMakeLists.txt — ar_sim 构建与 ctest 注册（`control/sim/CMakeLists.txt`）
7. control/tools/README.md — plot_sim/plot_convergence/animate_sim/esc_monitor/ar_tuner_debug 用法（`control/tools/README.md`）
8. control/ui/README.md — Web 调试 UI 架构与 WS 协议 scope（`control/ui/README.md`）
9. control/控制算法开发文档.md — §1.5 指标、§5 辨识、§10.2 验证矩阵、§10.5 差距清单（`control/控制算法开发文档.md`）
10. docs/adaptive_autopilot_research/自动舵自适应算法调研与最大海况适应性分析.md（`docs/adaptive_autopilot_research/`）
11. docs/auto_tuning/ 三文档（`docs/auto_tuning/辨识流程原理推导与工作流程.md` 等）
12. docs/ship_energy_research/MPC与船舶节能算法调研文档.md 及 make_ppt.py（MMG 对比表）（`docs/ship_energy_research/`）
13. docs/esc_parameter_reduction/README.md 与 docs/ESC减参方案设计文档.md（`docs/esc_parameter_reduction/`）
14. sim_results/ 产物与图像原图（`sim_results/*.png|csv|gif`，本文逐一查看的 5 张重点图）
15. graphify-out/graph.json — 结构交叉验证（`graphify query` 查询确认 sim 内核调用关系）
