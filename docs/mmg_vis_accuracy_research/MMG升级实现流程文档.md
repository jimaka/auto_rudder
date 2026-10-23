# MMG升级实现流程文档

> 编制日期：2026-10-23。
> 编制依据：《船舶MMG模型仿真可视化与模型精度优化调研报告》（本目录，下称"调研报告"）第 5 章给出的三阶段升级路线，本文档把该路线落成可执行的实施流程。文中"报告 §x.y"均指调研报告章节，`文件:行号`均为仓库实测出处。

## 1. 目的与依据

本仓库自动舵仿真平台的仿真内核 `control/sim/nomoto_plant.h` 目前是 Nomoto 一阶响应模型 $T\dot r+r=K\delta$（K/T 三档船参硬编码：typical 0.2/8、fast 0.5/3、slow 0.1/20，见 `control/sim/scenarios.h:88-90`），叠加舵机一阶惯性与风浪扰动，配套七形态仿真场景（`ar_sim`）、Python 离线可视化链、RLS 在线辨识与 ESC 自动调参、单文件 Web 调试 UI，构成"Nomoto 基线 + 完整工具链"的工程格局。

升级动机（调研报告核心结论）：Nomoto 模型是"舵角→艏向"通道的线性低阶近似，无法表达横荡、船-桨-舵干涉与大舵角非线性等真实操纵物理；MMG 模型是船舶操纵性预报的国际事实标准，工程精度量级为"旋回 5–10%、Z 形 15–20%"，且 Nomoto 的 $K$、$T$ 正是 MMG 线性导数在小漂角线性化、消去 $v_m$ 后的解析导出量——**从 Nomoto 升级到 MMG 是"恢复被消去的物理"，而非更换不相干的模型体系**（报告 §1、§2.1）。模型精度瓶颈不在方程形式而在参数获取质量（报告 §2.4），这决定了阶段二（参数体系）与阶段一（内核替换）必须相继实施。

本文档范围：把调研报告 §5.2 的三阶段路线（近期内核替换 / 中期参数体系与在线辨识 / 远期灰箱混合与可视化升级）落成可执行流程——阶段一详写到步骤级，阶段二写到任务级，阶段三写到方案级；并给出验证与回归保障、风险回退与里程碑估算。

## 2. 现状盘点与可复用资产

升级的核心判断是：**只需更换被控对象植物模型，其余链路全部复用**。现有资产盘点如下（详细出处见 `.scratch/mmg-research/05-repo-assets.md`）：

| 资产 | 现状 | 复用方式 |
|---|---|---|
| 仿真内核 | `control/sim/nomoto_plant.h`：3 状态（`r_` 转首率 deg/s、`psi_` 航向 deg、`delta_act_` 实际舵角 deg）；舵机一阶惯性 $\tau_s$=0.3 s + 舵速限幅 10°/s + 舵角限幅 ±35°（`nomoto_plant.h:18-22,52-57`）；显式欧拉 $dt$=0.02 s（50 Hz，与控制器同节拍） | 被替换对象；其舵机环节逐行移植进 MMG 内核 |
| 扰动模型 | `control/sim/disturbances.h`：恒值风致等效舵角 2.0°、0.1 Hz 波浪 1.0°、量测噪声 ±0.2°/±0.1°/s，海况 0~3 映射 ×0/×1/×2/×3 | 阶段一原样保留（等效扰动舵角注入），阶段三预留力/力矩级注入接口 |
| 七形态场景 | `control/sim/main.c`：`--all/--scenario`、`--validate`、`--ident`、`--trial`、`--esc`、`--tune`、`--maneuver`（六机动）；退出码 0=PASS/1=FAIL/2=INVALID/3=IO（`main.c:40`）；Leg 状态机 + 三类触发可直接承载 IMO 标准 Z 形/旋回工况 | 原样复用；新增 `--plant` 开关选择被控对象 |
| CSV 接口 | 通用场景 11 列 `index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode`（`simulator.h:422`）；tune 收敛 35 列（`simulator.h:1001-1005`）；50 Hz 全量 / 1 Hz 采样 | 只增不改：MMG 状态列追加在后，既有工具不受影响 |
| 可视化三件套 | `plot_sim.py`（五子图 + `--polar` 极坐标 + `--grid` 平铺 + `--metrics`）、`plot_convergence.py`（收敛三图）、`animate_sim.py`（GIF/MP4）；`plot_sim.py:37-47` 仅强校验 11 个必需列存在、按列名取数 | 增列后零改动兼容；MMG 分量级绘图（$X_H/X_P/X_R$ 分解）按需新增可选面板 |
| 调参监测 | `esc_monitor.py` 六联图、`tuner_debug_monitor.py` + `ar_tuner_debug` CLI、`tuner_debug_accept.py` 9 组 49 项断言 | 原样复用（只读遥测，与植物模型无关） |
| Web 调试 UI | `control/ui/debug_ui.html` 单文件应用：三路 Canvas 实时曲线、WS 对接真实 ECU（scope：pd/sched/id/tuner/store/mode），内置 Nomoto JS 仿真器（K=0.18、T=8.5、50 Hz） | 原样复用；内置仿真器升级为 MMG 属阶段三可选演进 |
| 测试体系 | ctest 注册 206 项，当前基线 **204/206**（两项为既有性能门限失败：`sim_all` 慢船 5% 调节时间 35.72 s>30 s、`sim_validate` 调节时间+操舵频次 12 次/min>6，门限口径未动，见 `.scratch/control-bugfix/implementation-round3.md`）；Release + ASan/UBSan 双工具链；`tuner_debug_accept.py` **49/49 PASS**；`control/tools` Python 单测 **60/60**；`control/tests/` gtest 用例 111+（C++17 gtest 经 `extern "C"` 包含 C 头文件） | 全套沿用；MMG 新增用例在此体系内注册 |

**工程接缝**：`simulator_t` 内嵌 `nomoto_plant_t plant;`（`simulator.h:155`），各 runner 经 `nomoto_plant_step()/nomoto_plant_step_disturb()` 推进；`simulator_init()` 默认 K=0.2/T=8.0（`simulator.h:174`）。升级的全部侵入点就集中在这一处植物嵌入与逐拍调用上——这是"换植物模型即可复用整条链路"的代码级依据。

## 3. 总体实施路线

按调研报告 §5.2，升级分三阶段推进，阶段间设验收门，验证数据与辨识结果反向回注形成闭环：

![](figures/fig12_impl_roadmap.png)
<p align="center">图12：MMG 升级三阶段实施路线图——各阶段目标/关键任务/验收门/预计工作量，以及"验证数据回注·辨识结果反馈·模型迭代修正"的跨阶段反馈环</p>

- **阶段一（近期）：MMG 内核替换**。按报告 §2 的 MMG 标准方程实现 3-DOF 模块并接入 `ar_sim`，工具链零改动复用；以 KVLCC2 公开参数 + 开源实现交叉验证作为出口判据。详见第 4 章。
- **阶段二（中期）：参数获取与在线辨识**。建立"经验公式初值 → CFD 虚拟 PMM 精取 → 在线辨识微调"的参数标定—微调链（报告 §4.2、§4.3），把现有 RLS 辨识链从 Nomoto (K,T) 扩展到 MMG 导数子集。详见第 5 章。
- **阶段三（远期，可选演进）：灰箱混合与可视化升级**。MMG 骨架 + 力/力矩级 NN 残差补偿（精度提升约 30–50%，报告 §4.4），Web 三维/数字孪生可视化（报告 §3.5）。详见第 6 章。

三阶段的依赖关系：阶段二依赖阶段一的内核与参数集载体；阶段三依赖阶段二的数据积累。反馈环的含义：阶段二/三获得的实船/试验数据用于修正阶段一交付的参数集，模型迭代不推翻已验收的链路。

## 4. 阶段一：MMG 内核替换（近期）

### 4.1 新增 `control/sim/mmg_plant.h`

**C 语言约定**（与全仓库一致，见 `control/C语言移植修改记录.md` §4 与 `CONTEXT.md"架构决策的落点"`）：C99 header-only，全部函数 `static inline` + `extern "C"` 保护；类型 `xxx_t` typedef 结构体；函数命名 `<模块前缀>_<snake_case>`，`self` 恒为首参；单元测试为 C++17 gtest，CMake `project(... C CXX)`（`control/CMakeLists.txt:2`）。接口与 `nomoto_plant.h` 同构（init/reset/step 三件套），便于在 `simulator_t` 接缝处切换：

```c
typedef struct {
    /* 船体主尺度与惯量（有量纲） */
    double Lpp, B, d, rho, x_G, m, I_zG;
    double mx, my, Jzz;              /* 附加质量/附加惯量矩 */
    /* 船体水动力导数（prime 无因次） */
    double R0, Xvv, Xvr, Xrr, Xvvvv;
    double Yv, Yr, Yvvv, Yvvr, Yvrr, Yrrr;
    double Nv, Nr, Nvvv, Nvvr, Nvrr, Nrrr;
    /* 螺旋桨 */
    double Dp, tP, wP0, k0, k1, k2, xP;
    /* 舵与船-舵干涉 */
    double AR, HR, tR, aH, xH, xR, lR;
    double eps, kappa, gammaR_p, gammaR_n, f_alpha;
    /* 舵机（沿用 nomoto_plant 口径） */
    double tauS, ddotMax, dMax;
} mmg_params_t;

typedef struct {
    mmg_params_t p;
    double u_, v_, r_;               /* m/s, m/s, rad/s（对外口径 deg/s） */
    double psi_, x_, y_;             /* deg, m, m */
    double delta_act_;               /* deg */
    double nps_;                     /* 桨转速 rps */
} mmg_plant_t;

static inline void   mmg_plant_init(mmg_plant_t* self, const mmg_params_t* p,
                                    double speed_mps, double nps);
static inline void   mmg_plant_reset(mmg_plant_t* self, double psi_0);
static inline double mmg_plant_step_disturb(mmg_plant_t* self, double rudder_deg,
                                            double dt, double disturb);
static inline double mmg_plant_step(mmg_plant_t* self, double rudder_deg, double dt);
static inline void   mmg_params_kvlcc2(mmg_params_t* p);   /* KVLCC2 公开参数集 */
```

**数学内容**（报告 §2.1–§2.2 的直接实现）：三自由度运动方程

$$
\begin{aligned}
(m+m_x)\dot u - (m+m_y)\,v_m r - x_G m r^2 &= X_H + X_P + X_R\\
(m+m_y)\dot v_m + (m+m_x)\,u r + x_G m\dot r &= Y_H + Y_P + Y_R\\
(I_{zG}+x_G^2 m+J_{zz})\dot r + x_G m(\dot v_m + u r) &= N_H + N_P + N_R
\end{aligned}
$$

左端质量阵求逆得标准状态空间形式 $\dot\xi=M^{-1}(F(\xi,\delta,n_P)+\text{离心力项})$；船体力取 $v_m'$、$r'$ 的三阶多项式（$X_H'$ 偶项为主、$Y_H'/N_H'$ 奇项为主，含 $R_0'$ 直航阻力）；桨推力 $X_P=(1-t_P)\rho n_P^2D_P^4K_T(J_P)$，$K_T=k_2J_P^2+k_1J_P+k_0$，伴流按 $\frac{1-w_P}{1-w_{P0}}=1+(1-e^{-C_1|\beta_P|})(C_2-1)$ 修正；舵力 $X_R=-(1-t_R)F_N\sin\delta$、$Y_R=-(1+a_H)F_N\cos\delta$、$N_R=-(x_R+a_Hx_H)F_N\cos\delta$，$F_N=\frac12\rho A_RU_R^2f_\alpha\sin\alpha_R$，$f_\alpha=6.13\Lambda/(\Lambda+2.25)$，$\gamma_R$ 左右舷分段取值。位姿积分 $\dot x_0=u\cos\psi-v_m\sin\psi$、$\dot y_0=u\sin\psi+v_m\cos\psi$、$\dot\psi=r$。

**实现要点**：无因次化采用 prime 体系（力除以 $\frac12\rho L_{pp}dU^2$，力矩除以 $\frac12\rho L_{pp}^2dU^2$，$r'=rL_{pp}/U$）；舵机环节从 `nomoto_plant.h:52-57` 逐行移植（一阶惯性 + 舵速/舵角限幅），保证执行器动力学口径不变；积分沿用显式欧拉 $dt$=0.02 s（与控制器同节拍，50 Hz），若旋回工况数值精度不足可局部升级 RK2——单拍预算极充裕（见 4.5）；航向每拍归一化到 $(-180,180]$，复用 `ar_normalize_angle_deg()`；扰动在阶段一仍以等效扰动舵角 $\delta_{\text{eff}}=\delta_{\text{act}}+\delta_{\text{disturb}}$ 注入（与现有 `disturbances.h` 对齐），结构体预留力/力矩级扰动入口供阶段三使用。

### 4.2 参数集：KVLCC2 无量纲导数表

首套参数取标准验证船型 **KVLCC2**（Yasukawa–Yoshimura 2015 公开全套参数，报告 §2.3；数值实例取自开源实现 shipmmg 测试夹具内嵌的 L7 船模参数，与本仓库交叉验证基准同源）：

| 参数组 | 数值 |
|---|---|
| 主尺度（L7 船模 / 实船） | $L_{pp}$=7.00 m / 约 320 m；$B$=1.27 m；$d$=0.46 m；$\nabla$=3.27 m³；$x_G$=0.25 m |
| 桨/舵几何 | $D_P$=0.216 m；$H_R$=0.345 m；$A_R$=0.0539 m²；$\eta=D_P/H_R$ |
| 附加质量（无因次） | $m_x'$=0.022，$m_y'$=0.223，$J_{zz}'$=0.011 |
| 桨 | $t_P$=0.220，$w_{P0}$=0.40，$x_P'$=−0.690；$k_0$=0.2931，$k_1$=−0.2753，$k_2$=−0.1385 |
| 舵干涉 | $t_R$=0.387，$a_H$=0.312，$x_H'$=−0.464，$x_R'$=−0.500，$l_R'$=−0.710 |
| 舵来流 | $\varepsilon$=1.09，$\kappa$=0.50，$\gamma_{R+}$=0.640，$\gamma_{R-}$=0.395，$f_\alpha$=2.747 |
| 直航阻力 | $R_0'$=0.022 |
| $X$ 导数 | $X_{vv}'$=−0.040，$X_{vr}'$=0.002，$X_{rr}'$=0.011，$X_{vvvv}'$=0.771 |
| $Y$ 导数 | $Y_v'$=−0.315，$Y_r'$=0.083，$Y_{vvv}'$=−1.607，$Y_{vvr}'$=0.379，$Y_{vrr}'$=−0.391，$Y_{rrr}'$=0.008 |
| $N$ 导数 | $N_v'$=−0.137，$N_r'$=−0.049，$N_{vvv}'$=−0.030，$N_{vvr}'$=−0.294，$N_{vrr}'$=0.055，$N_{rrr}'$=−0.013 |

经验公式估算路径：目标船型无公开参数时，按"线性导数精算、非线性导数粗估"策略组织（敏感性分析依据：线性导数对操纵运动影响大、非线性导数影响小，报告 §4.4），线性导数用经验回归公式估算初值，交由阶段二精化。注意 $t_R$、$a_H$、$x_H$ 三个船-舵干涉系数是实船尺度效应最敏感、最难确定的参数（报告 §2.2），是阶段二实船微调的首要对象。

三档船参映射：为保持七形态场景的 typical/fast/slow 三档压力测试能力，以 KVLCC2 为 typical 基准，fast/slow 变体通过对主尺度与线性导数做定向摄动生成（仅作控制器鲁棒性压力测试，不代表真实船型），在场景层与 `--K/--T` 三档一一对应。

### 4.3 `ar_sim` 增加植物选择开关

- **CLI**：新增 `--plant nomoto|mmg`，**默认 nomoto**（现有 ctest 基线行为零变化）；解析风格沿用 `main.c` 现有 `strcmp(a, "--xxx")` + `take_val()` 取值模式（`main.c:137-194`），非法值按退出码 2（INVALID）处理。`--validate` 拒绝参数覆盖的既有惯例延伸到 MMG 模式。
- **接缝实现**：`simulator_t` 中的植物改为"标签联合"——`plant_kind_t` 枚举 + `nomoto_plant_t/mmg_plant_t` 联合体，各 runner 内在植物推进点按标签分发；不引入虚函数/堆分配，与现有 C99 风格一致。`simulator_init()` 默认路径保持 Nomoto 不变。
- **K/T 语义桥接**：MMG 模式下 `--K/--T` 不再直接驱动植物，而是作为辨识器观测通道的名义等效值（$K$、$T$ 由 MMG 线性导数解析导出，用于极点配置基线 $K_p=\omega_n^2T/K$、$K_d=(2\zeta\omega_nT-1)/K$ 与 `--ident/--trial/--esc/--tune` 各形态的 PASS 判据对标）。
- **CSV 兼容**：11 个必需列保持原名原义不变，MMG 增补状态列 `u,v,x,y,nps` 追加在 `mode` 之后。`plot_sim.py:37-47` 仅校验必需列存在并按列名取数，增列不破坏任何现有工具；MMG 分量级绘图（$X_H/X_P/X_R$ 受力分解曲线）作为 `plot_sim.py` 的可选新面板另行追加，不改默认行为。

### 4.4 逐步实施步骤清单

| # | 步骤 | 改动文件 | 验收方法 |
|---|---|---|---|
| 1 | 建 `mmg_params_t`/`mmg_plant_t` 骨架与 init/reset，接入构建 | `control/sim/mmg_plant.h`（新增） | 编译通过、头文件自包含 |
| 2 | 舵机环节移植（一阶惯性 + 双限幅） | 同上 | gtest：与 `nomoto_plant` 舵机阶跃响应逐位一致 |
| 3 | 船体三阶多项式模块 $X_H/Y_H/N_H$ | 同上 | gtest：给定 $(v_m',r')$ 的手算值逐点对比 |
| 4 | 桨 $J$–$K_T$ 推力 + 伴流修正 | 同上 | gtest：直航工况 $u$ 收敛到平衡点 |
| 5 | 舵力 $F_N$/$t_R/a_H/x_H$ + $\gamma_R$ 分段 | 同上 | gtest：小舵角线性区力矩斜率符号与量级 |
| 6 | 质量阵求解 + 三方程积分 + 位姿运动学 | 同上 | gtest：直航数值稳定、长时积分有界 |
| 7 | KVLCC2 参数集工厂 `mmg_params_kvlcc2()` | 同上 | gtest：参数逐字段与 §4.2 表核对 |
| 8 | `simulator.h` 植物抽象 + `main.c` `--plant` 开关 | `control/sim/simulator.h`、`main.c` | `--plant nomoto` 全量输出与基线逐字节一致（ctest） |
| 9 | CSV 列扩展 + 工具链兼容验证 | `simulator.h`、`control/tools/` | `plot_sim.py`/`animate_sim.py` 对 MMG CSV 正常出图，tools 单测 60/60 不劣化 |
| 10 | 交叉验证脚本：35° 旋回 + 10°/10°、20°/20° Z 形对标 | `control/tools/`（新增脚本） | 与 shipmmg/pymaneuvering 同参数同工况输出对比，指标误差 ≤15% |
| 11 | ctest 注册 MMG 冒烟 + gtest 用例入库 | `control/sim/CMakeLists.txt`、`control/tests/` | ctest 全绿（基线不劣化 + 新增用例全过） |

### 4.5 验证门（阶段一出口判据）

1. **回归**：ctest 基线 204/206 不劣化（两项既有失败口径不变），新增 `sim_mmg_*` 冒烟与 gtest 用例全过；Release + ASan/UBSan 双链无报告；`tuner_debug_accept.py` 49/49、tools 单测 60/60 不受影响。
2. **交叉验证**：KVLCC2 参数下复现 35° 旋回（进距 $A_d$、战术直径 $D_T$、定常旋回直径 $D_s$）与 10°/10°、20°/20° Z 形（超越角），与开源实现 shipmmg（`pip install shipmmg`，JASNAOE 标准）、pymaneuvering 的输出对比，**操纵指标相对误差 ≤15%**。容差依据：SIMMAN 2020 行业统计量级为旋回约 7%、Z 形约 16%（报告 §2.4），同参数同工况的实现间对比应显著优于该量级，取 15% 为从严上限。
3. **性能开销**：沿用 `--validate` 内置判据单拍 < 5000 μs（`simulator.h:1339-1342`），并以"MMG 单拍 ≤ 4× Nomoto 单拍实测值"为内部预算——Nomoto 单拍微秒级、余量 4 倍以上，MMG  flops 量级仍在预算内。
4. **数值稳健**：六机动形态全程数值有限（沿用 `simulator.h:1135-1147` 完成判据），旋回长时积分无发散。

## 5. 阶段二：参数获取与在线辨识（中期）

**目标**：建立"初值—精取—微调"三级参数标定链，并把现有 RLS 在线辨识从 Nomoto (K,T) 扩展到 MMG 导数子集。

### 5.1 参数获取三级路径

- **L0 经验公式初值**：线性导数用经验回归公式估算，非线性导数粗估；依据是"线性导数对操纵运动影响大、非线性影响小"的敏感性结论（报告 §4.4）。产出：`mmg_params_from_empirical()` 估算器，输入主尺度即得全参数初值。
- **L1 CFD 虚拟 PMM 精取**：用 RANS/URANS 数值复现斜拖/回转臂工况提取导数，线性导数误差 <10%、非线性 <20%，旋回直径与模型试验可相差 <4%（报告 §4.3）；**导数必须按目标航速对应的 Fr 提取**，低速工况单独取参。成本数天~数周（算力），远低于水池试验数月排期。产出：覆盖目标航速点的导数表。
- **L2 实船数据微调**：以 L1 结果为骨架，用实船试航旋回/Z 形数据在既有值邻域内微调（CMA-ES 类全局优化，文献实例为 12 个参数含 $t_R,a_H,x_H',\varepsilon,\kappa,\gamma_R$）；探索半径须受限——文献中 $a_r$=0.6 的大半径探索已出现过拟合（报告 §4.2）。产出：实船标定参数集 + 微调记录。

### 5.2 在线辨识链扩展

现有辨识链（`control/include/nomoto_identifier.h`）：后向欧拉离散回归 $\phi_k=[\delta_k,\ -(r_k-r_{k-1})/\Delta t]^T$、$y_k=r_k$、$\theta=[K,T]^T$，RLS 遗忘因子 $\lambda$=0.98，激励门 $|\delta|>3°$ 且 ($|r|>0.5°$/s 或 $|dr|>0.2°/s^2$)，物理门限 $K\in(0,2]$、$T\in[1,60]$，自降频 `beat_sec`=1 s，验收残差 RMS < 5%·$r_{\max}$（开发文档 §1.5、§5）。扩展方案：

- **新增 `control/include/mmg_identifier.h`**（或先在 `control/tools/` 做离线原型再固化）：利用 MMG 三方程对水动力导数天然线性的性质，把纵荡/横荡/艏摇方程改写为关于导数向量的线性回归，回归量由 $(u,v,r,\delta,n_P)$ 与加速度差分构造——与 Nomoto 辨识"离线 LS 与在线 RLS 共用回归量构造"的范式一致（开发文档 §5.2）。
- **纳入在线辨识的子集**（敏感性最高且决定航向稳定性与舵效）：线性导数 $Y_v',N_v',Y_r',N_r'$ + 舵干涉系数 $t_R,a_H,x_H$。**固定项**：三阶非线性导数（对操纵运动影响小、共线性强，由 L0/L1 给定后锁定）与附加质量 $m_x',m_y',J_{zz}'$（结构性参数，随船型主尺度确定）。
- **工程机制全部平移**：激励门与物理门限（门限值换成各导数的物理合理域）、自降频、协方差每拍对称化 + NaN 自检（既有 N-01 修复经验，见 `.scratch/control-bugfix/implementation-round3.md`）、`valid=false` 不进极点配置的链路守卫，逐一对应复用。
- **共线性防护前置**：先做 VIF 共线性诊断与参数集缩减再投辨识（文献证据表明这比更换辨识算法收益更大，报告 §4.2）；辨识交付必须附不确定度报告（LS 协方差近似或重复辨识散布）。
- **激励升级**：由现有"Z 形翻转周期 $\geq\max(4T,\,4/(\zeta\omega_n))$"（`simulator.h:196-203,782-785`）的量化经验，升级为"大角度 Z 形 + 旋回 + PRBS/随机操纵"组合（报告 §5.2）；现有 zigzag/circles 序列框架直接承载前两项，新增 `--maneuver prbs` 激励形态。

### 5.3 阶段二验收标准

| 任务 | 改动文件 | 验收标准 |
|---|---|---|
| 经验公式估算器 | `control/sim/` 或 `control/include/`（新增） | 对 KVLCC2 主尺度回算，线性导数与 §4.2 表同量级、符号正确 |
| CFD 虚拟 PMM 取参 | 仓库外算力任务 + 参数文件入库 | 线性导数误差 <10% 量级（对标文献，报告 §4.3）；按目标 Fr 提取 |
| 导数子集在线辨识 | `control/include/mmg_identifier.h`（新增）、`simulator.h`、`main.c`、`control/tests/` | 真值回灌试验（用 `mmg_plant` 生成数据回灌辨识器，范式同开发文档 §5.6）：线性导数收敛误差 ≤10%；无激励保护、坏数据防御、协方差有界等守卫用例全过 |
| 闭环判据对齐 | 同上 | $K/T$ 等效值判据沿用现有体系类比：`--ident` 严格门槛（|K̂−K|<0.05、|T̂−T|<2.0，`main.c:226`）映射到 MMG 等效 (K,T)；`--esc/--tune` 的 ≤25% 相对误差门槛（`simulator.h:684-688,961-979`）口径不变；辨识模型重构训练工况的 IMO 操纵指标误差以文献 Ridge 量级 0–2.4% 为参考目标（报告 §4.2） |

## 6. 阶段三：灰箱混合与可视化升级（远期，方案级，可选演进）

- **MMG+NN 灰箱混合**：保留 MMG 物理骨架，在力/力矩层面并联前馈神经网络残差补偿，以 MMG 已知结构性残差量级（约 20%）作为 NN 输出限幅，配 kNN 距离 OOD 检测抑制训练分布外输出；文献结论为预测精度较纯 MMG 平均提升约 30–50%，且仅千级样本即可训练（报告 §4.4）。补偿位置选力/力矩级而非轨迹级，保持 MMG 结构完整、可做力分解与因果分析；另可探索 SINDy 从数据中稀疏发现 MMG 缺失的非线性项结构。
- **可视化升级**：沿"Three.js（3D 姿态）+ Plotly.js（时序）+ WebSocket"的 Web 数字孪生路线扩展 `control/ui/`——该组合是业界官方机构验证过的范式（报告 §3.5），且本仓库 Web UI 已有 WS 协议骨架（sensor/params_ack/status scope），只需扩展姿态流通道；内置 JS 仿真器同步升级为 MMG。若面向培训/验收演示，再评估 Unity/Unreal 视景的水动力内核外置注入模式。
- **HIL 部署评估**：C 内核单拍微秒级，对照 `--validate` 单拍 < 5000 μs 判据余量 4 倍以上，天然满足 1–10 ms 硬实时约束（报告 §3.6），可作为控制器装船前 HIL 验证的被控对象模型。
- **定位声明**：阶段三为可选演进，以阶段一/二完成与实船数据积累为前提，立项时单独评审。

## 7. 验证与回归保障

- **新增 gtest 用例建议清单**（`control/tests/test_mmg_plant.cpp` 等，C++17 gtest 经 `extern "C"` 包含）：舵机一致性（与 Nomoto 舵机逐位一致）、船体力手算点、桨推力平衡点、舵力线性区斜率、质量阵求逆正确性、参数工厂逐字段核对、直航稳定性、旋回有界性、reset 语义、扰动注入路径、低速病态防护（$U\to0$ 分支）；`test_mmg_identifier.cpp`：无噪收敛、带噪收敛、无激励保护、坏数据防御、参数慢变跟踪、自降频任意调用率——逐一对应开发文档 §5.6 的收敛性单测范式。
- **ctest 注册**：新增 `sim_mmg_validate`、`sim_mmg_maneuver_zigzag` 等冒烟，沿用 `control/sim/CMakeLists.txt:24-36` 的注册方式；**零改动原则验证**：`--plant nomoto` 下全部既有输出与基线逐字节一致，204/206 基线不劣化、49 PASS 与 60/60 不受影响。
- **性能判据沿用现有体系**：超调 ≤10%、5% 调节时间 ≤30 s、稳态误差 ≤1°、操舵频次 ≤6 次/min、单拍 < 5000 μs（开发文档 §1.5、§10.2）。
- **文档同步要求**：`control/控制算法开发文档.md` §10.2 增补 MMG 被控对象段落与验证矩阵行、§1.6 追溯矩阵补 MMG 行；`control/控制算法代码说明文档.md` 补模块说明；`CONTEXT.md` 领域术语增补（MMG、漂角 $\beta$、水动力导数、船-舵干涉系数等）；项目根 `AGENTS.md` 无相关条目，无需改动。

## 8. 风险与回退

| 风险 | 影响 | 缓解措施 | 回退点 |
|---|---|---|---|
| 目标船参数获取难 | 内核有参数空转 | L0 经验公式 + L1 CFD 双路径；KVLCC2 公开参数先行打通全链路 | 仅交付 KVLCC2 基准内核，目标船参数延后至阶段二 |
| 辨识共线性/参数漂移 | 导数估计有偏、抵消效应 | VIF 诊断 + 参数集缩减前置；Ridge 正则化；富激励组合（大角 Z 形+旋回+PRBS） | 在线辨识收缩到 4 个线性导数，其余参数固定 |
| 实时性 | 50 Hz 节拍超时 | 欧拉单拍 flops 量级远低于 5000 μs 判据；必要时裁剪 $X_{vvvv}$ 等高阶项 | 积分降档或关闭非关键模块，内核保持 Nomoto 可用 |
| 验证数据缺失（KVLCC2 以外） | 验收无基准 | 以 shipmmg/pymaneuvering 输出为代理基准；SIMMAN 统计量级作参照系 | 阶段一验收门仅对 KVLCC2 生效 |
| 工具链破坏 | 可视化/调参链回归 | `--plant` 默认 nomoto；CSV 只增列不改列；零改动原则纳入 ctest | 开关即回退，秒级恢复基线 |
| 尺度效应 | 模型尺度参数用于实船预报有系统偏差 | 阶段二实船数据微调把尺度效应吸收进参数修正量 | 模型尺度参数仅用于算法开发与验证，不外推实船 |

## 9. 里程碑与工作量估算

| 阶段 | 任务 | 产出 | 预估人日 | 依赖 |
|---|---|---|---|---|
| 一 | MMG 内核开发（步骤 1–7） | `mmg_plant.h` + gtest 用例 | 12 | 调研报告（已完成） |
| 一 | CLI/CSV 接入（步骤 8–9） | `--plant` 开关、兼容验证 | 3 | 内核开发 |
| 一 | 交叉验证与验收（步骤 10–11） | 对标报告、ctest 注册 | 5 | 上述两项 |
| 二 | 经验公式估算器 + CFD 虚拟 PMM 取参 | 目标船导数表 | 12（CFD 算力周期另计） | 阶段一完成 |
| 二 | 在线辨识链扩展 + 激励/诊断升级 | `mmg_identifier.h`、PRBS 形态 | 12 | 参数初值可得 |
| 二 | 真值回灌验收 + 不确定度报告 | 辨识验收报告 | 6 | 上述两项 |
| 三 | 灰箱混合 + Web 三维方案设计 | 立项方案 | 5（实施另立项） | 阶段二完成 + 数据积累 |

阶段一合计约 20 人日，阶段二合计约 30 人日（不含 CFD 排队与算力周期），阶段三立项后评估。

## 10. 附录：与调研报告的章节对照

| 本文档章节 | 调研报告依据 | 调研素材（`.scratch/mmg-research/`） |
|---|---|---|
| §1 目的与依据 | §1 引言、§2.1 末（Nomoto 与 MMG 的导出关系） | 01 §0、§7；05 §0 |
| §2 现状盘点 | §3.7 本项目可视化实践 | 05 全文（文件:行号级盘点） |
| §3 总体路线 | §5.2 三阶段路线建议 | 01 §7、03 §7、04 §6 |
| §4.1 MMG 内核 | §2.1–§2.2（方程与模块细节） | 01 §2–§3 |
| §4.2 参数集 | §2.3（标准船型） | 01 §5；shipmmg 测试夹具 KVLCC2 参数 |
| §4.5 验证门 | §2.4（SIMMAN 误差量级）、§3.6（实时性） | 01 §5.2–§5.3；04 §4 |
| §5 参数获取与辨识 | §4.2（辨识方法）、§4.3（数据获取） | 03 §2/§6/§7；04 §1 |
| §6 灰箱与可视化 | §4.4（结构改进）、§3.5（Web 数字孪生） | 01 §6；02 §5 |
| §7 验证与回归 | §4.5（验证与 UQ）；开发文档 §10 | 04 §4–§5；05 §5 |
| §8 风险与回退 | §4.1（误差来源四类） | 04 §1.5 |
