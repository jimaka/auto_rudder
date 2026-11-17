# MMG内核替换详细方案

> **2026-10-27 审查补充**：现有 MMG 实现的边界、接口与验证修正见[MMG 内核优化修改方案](MMG内核优化修改方案.md)。包含复算图、任务卡与验收条件；设计提议不等于代码已修复。

> **高速游艇修订（2026-10-26）**：主要应用目标调整为 **30 kn 以上高速游艇**，上限由目标船资料与验证确定。统一约束见[高速设计约束](../高速游艇30节以上设计约束.md)。原有低速/25 kn 算例、KVLCC2 参数和测试结果仅作历史或数值回归；本文新增要求尚未实现或完成高速实船验证。原有插图保留，旧图中的速度、海况域和路线不作为本次高速验收依据。

> 编制日期：2026-10-23。
> 上位文档：《MMG升级实现流程文档》（本目录）第 4 章"阶段一：MMG 内核替换"。本文档把阶段一细化到接口级、方程级、任务卡级、测试用例级，目标是工程师照着即可开工。
> 所有现状断言均标注仓库实测出处（`文件:行号`，行号以编制日 feat/c-port 分支为准）；KVLCC2 参数与方程实现细节以开源实现 shipmmg（JASNAOE 标准，参数源自 Yasukawa–Yoshimura 2015）为同源基准，确保交叉验证可对拍。

## 1. 目标、范围与术语

**目标**：实现 KVLCC2 3-DOF 参考内核与 Nomoto 兼容接缝，为 30 kn 以上高速游艇研发提供数值回归基础。35° 旋回与标准 Z 形仅用于离线参考，同参数实现按数值收敛预算对比，不再把通用 15% 差异作为交付线。目标船建模、包络监督及高速验证另按 §7.7 和上位流程执行。

**范围**：本章方程与接口骨架描述阶段一参考实现，尚未实现。它们不能直接作为滑行艇模型；目标船数据准备应同步开展，姿态/推进模型、有效域、HIL 和逐级海试是高速交付的必要后续任务。保留等效 K/T 与力/力矩接口，但其适用性需分工况验证。

**阅读路径建议**：实现工程师按 §2（现状）→§3（方程）→§4（骨架与算法）→§5（参数）顺序读即可开工；§6~§8 供集成与排期使用；§7 是验收方的检查单。

**术语与单位约定**：

- **prime 无因次体系**：力除以 $\frac12\rho L_{pp}dU^2$，力矩除以 $\frac12\rho L_{pp}^2dU^2$，速度除以 $U$，角速度取 $r'=rL_{pp}/U$；质量除以 $\frac12\rho L_{pp}^2d$，惯量除以 $\frac12\rho L_{pp}^4d$。本文档中凡带 `'`（代码中 `_dash` 语义）的符号均为 prime 无因次量。
- **坐标系**：空间固定系 $o_0-x_0y_0$ 描述航迹；船体系原点取重心 $G$（与交叉验证基准 shipmmg 一致），$x$ 向艏、$y$ 向右舷。状态量 $(u,v,r)$ 中 $v$ 为**重心处**横荡速度；力求解时用船中横荡速度 $v_m=v-r\,x_G$（$x_G$ 为重心偏离船中的纵向坐标）。合速度 $U=\sqrt{u^2+v_m^2}$，漂角 $\beta=\arcsin(-v_m/U)$。
- **IO 口径**：对外接口与 `nomoto_plant.h` 同口径——舵角、扰动、航向用度（deg），转首率用 deg/s；内核内部一律 SI（m/s、rad/s、rad）。换算集中在 step 入口与出口两处。
- **舵角符号**：取"$+\delta$ 产生 $+r$"为正方向（与仓库 Nomoto $K>0$ 口径一致）；与 shipmmg 对拍时若符号相反，统一在脚本层翻转而不改内核物理。

## 2. 现状解剖

本章回答两个问题：被替换对象的确切语义是什么（§2.1），以及替换动作会碰到哪些代码位置（§2.2）。所有行号均为编制日实测，若实施时行号漂移，以符号名为准重新定位——本节的价值在结构而非行号本身。

### 2.1 `nomoto_plant.h` 接口逐项剖析

被控对象全文 78 行（`control/sim/nomoto_plant.h`），剖析如下：

| 元素 | 位置 | 语义 | MMG 侧处置 |
|---|---|---|---|
| 头文件注释块 | 1-7 行 | 文件名 + 模型方程 + 状态清单 + "C99 header-only" 声明 | 同风格编写 |
| 头文件保护 / `extern "C"` | 8-9、13-15、74-77 行 | `NOMOTO_PLANT_H` 守卫；`#include <angle_utils.h>` | 照搬（`MMG_PLANT_H`） |
| 参数字段 | 18-22 行 | `K`(1/s，默认0.2)、`T`(s，默认8.0)、`tauS`(0.3 s)、`ddotMax`(10°/s)、`dMax`(±35°)，行内注释带默认值 | 舵机四字段原样保留进 `mmg_params_t` |
| 状态字段 | 24-26 行 | `r_`、`psi_`、`delta_act_`（尾随下划线=模块内部状态） | `mmg_state_t` 集中管理，SI 单位 |
| `init(self,K,T)` | 31-40 行 | 参数赋值 + 舵机默认值 + 状态清零 | `mmg_plant_init(self,p,u0,nps)` |
| `reset(self,psi_0)` | 43-45 行 | 状态清零、航向置 `psi_0`（参数不动） | `mmg_plant_reset(self,psi_0_deg)`，$u$ 回服务航速 |
| `step_disturb(self,cmd,dt,disturb)` | 49-67 行 | 52-57 行舵机一阶惯性+舵速/舵角双限幅；60 行 $\delta_{\text{eff}}=\delta_{\text{act}}+\text{disturb}$；61-63 行 Nomoto 欧拉积分；65 行 `ar_normalize_angle_deg` 归一化到 $(-180,180]$；返回航向 deg | 舵机段逐行移植；扰动注入点保持"舵机输出后、力模型前" |
| `step(self,cmd,dt)` | 70-72 行 | `disturb=0.0` 的便捷封装 | 同名同语义提供 |

关键结论：nomoto 植物的公共面只有"init/reset/step(_disturb) + 五个公开字段直读"，替换面极小；舵机子模型（52-57 行）是 MMG 舵机环节的常用简化等价形式，直接移植。

三点契约细节决定了集成方案的形状，值得单列：

1. **返回值契约**：`step` 系列返回推进后的航向 deg，但全仓库调用方均忽略返回值、改为直读 `plant.psi_` 字段（见 2.2 直读点清单）。MMG 侧保留返回值契约以免暗改调用习惯，但真正承担数据出口职责的是访问器层。
2. **参数直写契约**：runner 入口存在对 `plant.K/plant.T` 的直写（463、563、812、1079、1173 行）与直读（325-326 行极点配置、205-217 行运行校验）。MMG 没有 K/T 字段，这层契约必须由"等效桥接"（§4.4）或"模式分支"承接——这是植物抽象设计不可回避的痛点，也是 §6.1 中 MMG 模式跳过极点配置门槛的直接原因。
3. **复位契约**：`simulator_reset_trial_`（222-225 行）是每场试验的公共入口，注释明确要求"不得把上一场船态带入下一场"。MMG 的 `mmg_plant_reset` 必须保持同等强度语义：速度回到服务初值而非全零（全零会触发低速保护分支，使每场试验的前几秒都跑在病态区）。

### 2.2 挂钩点清单（文件:行号）

**simulator.h**（`control/sim/simulator.h`，1351 行）：

- 植物嵌入：`simulator_t` 内嵌 `nomoto_plant_t plant;`（155 行）；默认初始化 `nomoto_plant_init(&self->plant, 0.2, 8.0)`（174 行）；公共复位 `simulator_reset_trial_()` 调 `nomoto_plant_reset`（222-225 行）。
- 推进调用点（共 7 处）：`run_step` 374 行（`step_disturb`）、`run_ident` 499 行、`run_esc` 639 行、`run_tune_convergence` 873 行、`run_ident_trial` 1115 行（`step_disturb`）、`run_maneuver` 1200 行、`run_validation` 1309 行（`step_disturb`）。
- 状态直读点：`plant.psi_`（364-365、381、400、489、501-503、633、650-652、861、914-916、1108-1109、1113、1123-1125、1197、1203、1313-1316 行）、`plant.r_`（367-368、385、490、503、634、640、652、862、916、1111-1112、1125、1197、1315 行）、`plant.delta_act_`（369、384、491、502、635、651、863、915、1113、1124、1198、1315 行）。
- K/T 直读/直写：`plant.K/T` 参与极点配置（325-326 行）与运行参数校验（205-217 行 `simulator_valid_run_`）；各 runner 入口直写（463、563、812、1079、1173 行）。
- 采样结构：`sample_t` 10 字段（45-51 行）；CSV 写出 `simulator_export_samples_csv_`（414-436 行），表头 422 行、行格式 `%.17g`（425-427 行）；tune CSV 为独立通道 `simulator_export_tune_csv`（991 行起，表头 1001-1005 行，35 列）——阶段一不动。
- 实时性测量：`run_validation` 内 1302-1307 行用 `clock()` 只测 `simulator_control_step_`（控制律）耗时，**不含植物推进**；PASS 门槛 `maxStepMicros < 5000.0`（1339-1340 行）。MMG 性能基准需新增植物单拍测量点（见 §7.4）。

**main.c**（`control/sim/main.c`，518 行）：

- 帮助文本 21-41 行（新增 `--plant` 行）；`take_val` 43-57 行（拒绝 flag 形值）；数值解析 `parse_double`/`parse_int` 59-78 行；极点配置门槛 `pole_placement_ok` 80-86 行。
- CLI 解析主循环 134-200 行：各形态 flag（137-144 行）、带值选项（149-193 行）、未知参数拒绝（195-199 行）。`--plant` 解析插入点：144 行 `--dist` 分支之后。
- 各形态分支：`--ident` 210-234 行（PASS 门槛 226 行：$|\hat K-K|<0.05$、$|\hat T-T|<2.0$）；`--trial` 237-268 行（PASS 260 行：applied + 误差 ≤25%）；`--tune` 271-322 行；`--esc` 325-356 行；`--validate` 359-403 行（362-366 行显式拒绝 `--K/--T/--speed/--sea/--dist` 覆盖，内置矩阵 `vs[]` 373-378 行，每工况新建 `simulator_t` 隔离状态 380-399 行）；`--maneuver` 406-455 行（预置序列 427-441 行，PASS 444 行：completed 且 maxRudder ≤36°）；`--all/--scenario` 457-517 行（覆盖量注入 483-487 行，`sim.plant.K/T` 直写 491-492 行）。

**scenarios.h**：默认矩阵工厂 `scenarios_default_matrix`（85-92 行）：typical(0.2,8,120 s)、fast(0.5,3,120 s)、slow(0.1,20,180 s)。

**测试现状**：`control/tests/CMakeLists.txt` 15-26 行登记 10 个 gtest 目标，`gtest_discover_tests` 逐个发现（33-34 行，TIMEOUT 5 s）；命名风格 `TEST(Suite, CamelCaseCase)`，文件头注释说明被测对象与整改溯源（见 `test_nomoto_identifier.cpp` 头注）。CLI 回归用"进程内驱动 main.c"技巧：`#define main ar_sim_main` + `#include "../sim/main.c"`（`test_sim_cli.cpp` 1-11 行）。仿真层另有纯 C 夹具 `control/sim/test_simulator_regressions.c`（`check()` 计数风格）与 `test_simulation_metrics.c`，ctest 注册见 `control/sim/CMakeLists.txt` 24-38 行。

**构建**：`control/CMakeLists.txt`——`project(auto_rudder_control C CXX)`（2 行）、C99（5-7 行）、C++17（9-11 行）；`ar_headers` INTERFACE 库只加 `control/include` 头文件路径（22-23 行）；`control/sim/` 内头文件经同名目录相对包含（`simulator.h` 28-29 行 `#include "nomoto_plant.h"`）——`mmg_plant.h` 放 `control/sim/` 即可被同法包含。

从挂钩点分布可读出的改造次序约束：状态直读点数量（20+ 处）远多于推进点（7 处），若先改数据结构再补访问器，编译错误会淹没真实问题；正确次序是先建立分发助手（§4.3）并让 nomoto 路径经助手直通（逐字节等价），再引入 MMG 分支。这也是任务卡 K8 独立于 K6 之外单列、且验收用"nomoto 逐字节回归"（§7.6）的原因。

### 2.3 `plot_sim.py` / `animate_sim.py` 增列兼容性结论

`plot_sim.py` 的必需列校验（37-38 行 `COLUMNS`、41-55 行 `load_csv`）只检查 11 个必需列**存在**，经 `csv.DictReader` 按列名取数，**多余列被静默忽略**；`compute_metrics`（63-119 行）是 `simulator_compute_metrics` 的 Python 镜像，只消费 11 列；`animate_sim.py` 同构（26、41-64 行）。**结论：CSV 追加列后，既有工具可以继续解析旧列；这不代表其能表达高速物理状态或检查新增约束**；MMG 分量级绘图（$X_H/X_P/X_R$ 分解等）作为后续可选增强，不在参考分支门禁内；高速目标分支必须补齐实际轨迹、横摇/纵倾、加速度与有效域显示。

## 3. 数学模型定稿

本章定稿范围为 KVLCC2 排水型回归模型。高速目标采用独立参数集与模型配置，不通过缩短 KVLCC2 船长或提高其桨转速实现；4-DOF/6-DOF 与推进形式相关扩展见[高速设计约束](../高速游艇30节以上设计约束.md)。

本章给出要在代码中实现的精确方程集。实现基准与 shipmmg `mmg_3dof.py` 逐式对齐（同源可拍），即 Yasukawa–Yoshimura 2015 标准方法的工程化形式（调研报告 §2.1-§2.2）。

### 3.1 状态、运动学与无因次化

状态向量 $X=(u,v,r,x,y,\psi)$，其中 $v$ 为重心处横荡速度；船中横荡速度 $v_m=v-r\,x_G$。合速度、漂角与无因次量（含除零保护）：

$$
U=\sqrt{u^2+v_m^2},\qquad
\beta=\begin{cases}0,&U=0\\ \arcsin(-v_m/U),&U>0\end{cases}\quad
v'=\frac{v}{U},\quad r'=\frac{rL_{pp}}{U}\ (U>0,\ 否则取0)
$$

位姿运动学（定常流暂不考虑）：

$$
\dot x=u\cos\psi-v\sin\psi,\qquad
\dot y=u\sin\psi+v\cos\psi,\qquad
\dot\psi=r
$$

实现注记：$\beta$ 用 $\arcsin$ 而非 $\arctan2$ 是为了与 shipmmg 逐式一致（两者在 $|\beta|<90°$ 内等价）；$v'$ 取重心处 $v/U$（不做 $v_m$ 换算）同样是 shipmmg 口径，交叉验证时不要"自作聪明"修正这些细节——同形优先于局部优雅。

### 3.2 三自由度运动方程（含 $x_G$ 耦合）

$$
\begin{aligned}
(m+m_x)\dot u &= X_H+X_P+X_R+(m+m_y)\,v\,r+x_Gm\,r^2\\
\dot v&=\frac{x_G^2m^2ur-(N_H+N_R)\,x_Gm+\big[(Y_H+Y_R)-(m+m_x)ur\big](I_{zG}+J_{zz}+x_G^2m)}{(I_{zG}+J_{zz}+x_G^2m)(m+m_y)-x_G^2m^2}\\
\dot r&=\frac{N_H+N_R-x_Gm\,(\dot v+ur)}{I_{zG}+J_{zz}+x_G^2m}
\end{aligned}
$$

该形式即调研报告 §2.1 三方程对 $(\dot v,\dot r)$ 做 2×2 消元后的显式解（与 shipmmg 的 `d_u/d_v/d_r` 逐行一致），避免了每拍显式求逆质量阵。

实现注记：分母 $(I_{zG}+J_{zz}+x_G^2m)(m+m_y)-x_G^2m^2$ 为质量阵行列式，物理上恒正，但参数错误（如 $J_{zz}$ 漏折算、惯量差数量级）会使其逼近零甚至变号——`mmg_params_validate` 必须显式检查该行列式 $>0$（§7.1 用例 `ParamsValidateRejectsBad` 覆盖此项），把"量纲/数量级错误"挡在 init 阶段，而不是等仿真漂出怪值再排查。

### 3.3 船体水动力（三阶多项式）

$$
\begin{aligned}
X_H&=\tfrac12\rho L_{pp}dU^2\left(-R_0'+X_{vv}'v'^2+X_{vr}'v'r'+X_{rr}'r'^2+X_{vvvv}'v'^4\right)\\
Y_H&=\tfrac12\rho L_{pp}dU^2\left(Y_v'v'+Y_r'r'+Y_{vvv}'v'^3+Y_{vvr}'v'^2r'+Y_{vrr}'v'r'^2+Y_{rrr}'r'^3\right)\\
N_H&=\tfrac12\rho L_{pp}^2dU^2\left(N_v'v'+N_r'r'+N_{vvv}'v'^3+N_{vvr}'v'^2r'+N_{vrr}'v'r'^2+N_{rrr}'r'^3\right)
\end{aligned}
$$

奇偶约束：$X_H'$ 以偶项为主，$Y_H'/N_H'$ 以奇项为主。

实现注记：三式共用一个公共因子 $\frac12\rho L_{pp}dU^2$（$N_H$ 多乘一个 $L_{pp}$），代码中先算公共因子再乘多项式，减少重复运算也让量纲审查一眼可查；多项式用 Horner 形式并无必要（项数少、可读性优先），但**变量名必须与 §5.1 参数表逐字段同名**，使单测（`HullForceHandCalc`）能按"字段名↔公式符号"直读核对。拟合域限制（$|\beta|\le20°$）不做强行截断，只计数上报（§3.7 第 3 条）——截断会引入新的不连续，比多项式外推误差更难诊断。

### 3.4 螺旋桨推力（$J$–$K_T$ + 操纵伴流修正）

$$
\beta_P=\beta-x_P'r',\qquad
w_P=w_{P0}\exp\!\left(-4\beta_P^2\right)
$$

$$
J=\begin{cases}0,&n_P=0\\ \dfrac{(1-w_P)\,u}{n_PD_P},&n_P>0\end{cases}
\qquad
K_T=k_0+k_1J+k_2J^2,\qquad
X_P=(1-t_P)\,\rho\,K_T\,n_P^2D_P^4
$$

说明：伴流修正采用 shipmmg 的指数形式 $w_P=w_{P0}e^{-4\beta_P^2}$（等价于大阪大学实现的 $C_w=-4$ 方案），而非调研报告 §2.2 引用的 YY2015 原文 $C_1/C_2$ 分段式——理由是与交叉验证基准逐式同源，消除"公式同义不同形"的对拍误差；两族形式的差异已在文献验证中证明很小。阶段一 $n_P$ 取常值服务转速（$n_P=$ `p.nps0`），主机/转速动态不在范围内；`mmg_plant_t.nps` 字段独立存在，是为阶段二"转速可调/速-桨匹配"预留的挂载点。

### 3.5 舵力模型（$F_N$/Fujii $f_\alpha$/$u_R$/$v_R$/$\alpha_R$ 全链）

$$
\beta_R=\beta-l_R'r',\qquad
\gamma_R=\begin{cases}\gamma_{R-},&\beta_R<0\\ \gamma_{R+},&\beta_R\ge0\end{cases}
\qquad
v_R=U\,\gamma_R\,\beta_R
$$

$$
u_R=\begin{cases}
\sqrt{\eta\left(\kappa\varepsilon\cdot 8k_0n_P^2D_P^4/\pi\right)^2},&J=0\ (\text{桨尾流保底式})\\[2mm]
u(1-w_P)\,\varepsilon\sqrt{\eta\left[1+\kappa\left(\sqrt{1+\dfrac{8K_T}{\pi J^2}}-1\right)\right]^2+(1-\eta)},&J>0
\end{cases}
$$

$$
U_R=\sqrt{u_R^2+v_R^2},\qquad
\alpha_R=\delta_{\text{eff}}-\arctan2(v_R,u_R),\qquad
F_N=\tfrac12\rho A_RU_R^2f_\alpha\sin\alpha_R
$$

$$
X_R=-(1-t_R)F_N\sin\delta_{\text{eff}},\qquad
Y_R=-(1+a_H)F_N\cos\delta_{\text{eff}},\qquad
N_R=-(x_R+a_Hx_H)F_N\cos\delta_{\text{eff}}
$$

其中 $x_R=x_R'L_{pp}$、$x_H=x_H'L_{pp}$（有量纲，米）；$\eta=D_P/H_R$ 由几何直接算得；$f_\alpha$ 在 KVLCC2 参数集中直接给定（2.747），更换舵型时用 Fujii–Tsuda 公式 $f_\alpha=6.13\Lambda/(\Lambda+2.25)$ 重算（$\Lambda=H_R^2/A_R$）。扰动经 $\delta_{\text{eff}}$ 进入舵力链（见 3.6），与 nomoto 路径"扰动等效为舵角"口径一致。

实现注记：$\gamma_R$ 按 $\beta_R$ 符号分段是实船尾流左右舷不对称的工程表达，分段点 $\beta_R=0$ 处存在理论跳变；仿真中该跳变被 $\alpha_R$ 的 $\arctan2$ 平滑吸收，无需额外处理，但单测要覆盖分段两侧（`RudderLinearSlope` 的正负舵角激励即为此设）。$t_R,a_H,x_H$ 是尺度效应最敏感的三系数（调研报告 §2.2），代码中保持显式字段、不做任何"经验修正"，修正留给阶段二实船微调。

### 3.6 舵机与扰动复用说明

以下默认值仅用于参考分支兼容，不作为高速游艇许可值；高速执行器与随速包络另行标定。舵机子模型从 `nomoto_plant.h:52-57` 逐行移植：$\dot\delta=(\delta_{\text{cmd}}-\delta_{\text{act}})/\tau_s$ 经舵速限幅（±10°/s）后欧拉更新 $\delta_{\text{act}}$，再做舵角限幅（±35°）。扰动注入点保持"舵机输出之后、力模型之前"：$\delta_{\text{eff}}=\delta_{\text{act}}+\text{disturb}$，与 nomoto 60 行同口径；`disturbances.h` 零改动（`disturbances_disturb_angle()` 67-69 行照常由 runner 调用）。风/浪以等效舵角表达是阶段一的刻意简化；力/力矩级扰动入口在 `mmg_plant_t` 上预留（`fx_dist/fy_dist/fn_dist` 三字段，默认 0），供阶段三灰箱/环境模块使用。

注意扰动以"度"注入而舵力链内部是弧度——扰动换算与舵角指令共用同一处 deg→rad 入口（图 14 步骤①③），不在力模型内部再设换算点，避免两处换算口径漂移。

### 3.7 低速与除零保护策略

无因次化含 $1/U$、桨含 $1/n_P$、舵含 $1/J$，均为病态点。策略（全部分支保证输出有限）：

1. $U<U_{\min}$ 时，力求解与无因次化一律用 $U_{\text{eff}}=\max(U,U_{\min})$，位姿积分仍用真实 $(u,v)$；$U_{\min}$ 默认 $0.05u_0$（KVLCC2 L7 约 0.06 m/s）。
2. $n_P\le0$ 时 $J=0$，$u_R$ 走桨尾流保底式（3.5 第一支），$X_P$ 按 $K_T(J=0)=k_0$ 计算。
3. $|\beta|$ 超出 $|\beta|\le20°$ 拟合域时不在阶段一做外推修正，仅以 `betaOverflow_` 计数器记录越界拍数，供回归报告（大漂角/低速扩展属远期）。
4. 对高速目标新增模型有效域检查：速度、载荷、姿态或输入越界应标记 out_of_domain 并使目标船验证失败；上述数值保底不构成物理有效性，禁止静默切换 KVLCC2 继续验收。
5. 每步出口断言 $\dot u,\dot v,\dot r$ 与新状态全部 `isfinite`；任一非有限则状态回滚到本步入口并置 `fault_` 标志（runner 的 `finite` 判据随之 FAIL，与 `simulator.h` 现有 `isfinite` 链对齐，如 640、671 行）。

### 3.8 积分器选型决策

参考内核可从欧拉 20 ms 起步，但采用步长减半与高精度参考解验证后才能确定积分方案。分别使用 $dt$、$dt/2$、$dt/4$ 检查状态、轨迹与事件指标；必要时采用 RK2/RK4 或植物子步长，控制器节拍与植物积分步长可以不同。

数值误差预算应小于为模型物理误差预留的预算，不能用“15% 容差”吸收积分差异、坐标定义或不同舵机输入。高速模型的横摇、纵倾和执行器快动态需独立评估；KVLCC2 的时间常数不能证明高速模型的积分稳定性。Nomoto 默认分支保持原积分路径以支持兼容回归。

## 4. 软件设计

### 4.1 代码骨架（`control/sim/mmg_plant.h`）

结构设计三原则：**参数/状态/植物三层分离**（`mmg_params_t` 纯参数、`mmg_state_t` 纯状态、`mmg_plant_t` 组合二者加运行字段），使参数集可单独序列化与核对；**单位边界集中**（内部全 SI，deg 只出现在 step 签名与访问器）；**诊断字段只读外露**（`betaOverflow_`/`fault_` 尾随下划线表内部状态，供 runner 的有限性链与回归报告消费，不进控制环）。

遵循仓库 C 移植约定（`control/C语言移植修改记录.md` §4）：C99 header-only、全函数 `static inline` + `extern "C"` 保护、类型 `xxx_t`、函数 `mmg_plant_*` 前缀且 `self` 恒为首参、注释风格与 `nomoto_plant.h` 一致（块注释 + 行内字段注释带默认值）。骨架按"可直接编译"完整度给出（内部辅助函数略去函数体注释外的实现细节处均以公式编号注明出处）：

```c
/* mmg_plant.h
 * MMG 三自由度闭环仿真被控对象（阶段一，对照《MMG内核替换详细方案》§3 方程集）
 *   状态（SI）：u(纵荡 m/s)、v(重心横荡 m/s)、r(艏摇 rad/s)、
 *              psi(航向 rad)、x/y(位置 m)、delta_act(实际舵角 rad)
 *   对外 IO 与 nomoto_plant.h 同口径：舵角/扰动 deg、航向 deg、转首率 deg/s
 * C99 header-only：全部函数为 static inline
 */
#ifndef MMG_PLANT_H
#define MMG_PLANT_H

#include <math.h>
#include <stdbool.h>
#include <angle_utils.h>   /* ar_normalize_angle_deg / AR_PI */

#ifdef __cplusplus
extern "C" {
#endif

/* 参数集：prime 无因次导数 + 有量纲主尺度（默认来源 mmg_params_kvlcc2） */
typedef struct {
    /* 船体主尺度与惯量（SI） */
    double Lpp, B, d, rho, nabla, x_G;
    double m, I_zG, mx, my, Jzz;
    /* 船体水动力导数（prime 无因次） */
    double R0, Xvv, Xvr, Xrr, Xvvvv;
    double Yv, Yr, Yvvv, Yvvr, Yvrr, Yrrr;
    double Nv, Nr, Nvvv, Nvvr, Nvrr, Nrrr;
    /* 螺旋桨（xP 为 /Lpp 无因次） */
    double Dp, tP, wP0, xP;
    double k0, k1, k2;
    /* 舵与船-舵干涉（xR/xH/lR 为 /Lpp 无因次；gammaR_minus/plus 按 β_R 符号分段） */
    double AR, HR, tR, aH, xH, xR, lR;
    double eps, kappa, gammaR_minus, gammaR_plus, f_alpha;
    /* 舵机（与 nomoto_plant.h 同口径默认值） */
    double tauS, ddotMax, dMax;
    /* 服务工况与数值保护 */
    double u0;    /* 服务航速 (m/s) */
    double nps0;  /* 服务桨转速 (rps) */
    double uMin;  /* 低速保护阈值 (m/s)，默认 0.05*u0 */
} mmg_params_t;

/* 状态（全 SI；v 为重心处横荡速度，力求解时 v_m = v - r*x_G） */
typedef struct {
    double u, v, r;        /* m/s, m/s, rad/s */
    double psi, x, y;      /* rad, m, m */
    double delta_act;      /* rad */
} mmg_state_t;

typedef struct {
    mmg_params_t p;
    mmg_state_t  s;
    double nps;            /* 当前桨转速 (rps)，阶段一取常值 p.nps0 */
    /* 诊断计数（只读观测，不进控制环） */
    unsigned long betaOverflow_;  /* |β|>20° 的累计拍数 */
    bool          fault_;         /* 本步非有限回滚标志 */
    /* 力/力矩级扰动预留（阶段三环境模块用），默认 0 */
    double fx_dist, fy_dist, fn_dist;
} mmg_plant_t;

/* ---- 参数集 ---- */
static inline void mmg_params_kvlcc2(mmg_params_t* p);        /* §5 表全字段 */
static inline bool mmg_params_validate(const mmg_params_t* p);/* 有限性+关键量程 */

/* ---- 生命周期（语义对齐 nomoto_plant.h） ---- */
static inline void   mmg_plant_init(mmg_plant_t* self, const mmg_params_t* p,
                                    double u0_mps, double nps);
static inline void   mmg_plant_reset(mmg_plant_t* self, double psi_0_deg);
static inline double mmg_plant_step_disturb(mmg_plant_t* self, double rudder_deg,
                                            double dt, double disturb_deg);
static inline double mmg_plant_step(mmg_plant_t* self, double rudder_deg, double dt);

/* ---- 状态访问（供 simulator.h 分发助手调用，单位换算集中于此） ---- */
static inline double mmg_plant_psi_deg(const mmg_plant_t* self);
static inline double mmg_plant_rate_deg_s(const mmg_plant_t* self);
static inline double mmg_plant_rudder_deg(const mmg_plant_t* self);
static inline double mmg_plant_u_mps(const mmg_plant_t* self);
static inline double mmg_plant_v_mps(const mmg_plant_t* self);
static inline double mmg_plant_x_m(const mmg_plant_t* self);
static inline double mmg_plant_y_m(const mmg_plant_t* self);
static inline double mmg_plant_nps(const mmg_plant_t* self);

/* ---- 内部辅助（尾随下划线 = 模块内部，使用方不得依赖） ---- */
static inline void mmg_hull_forces_(const mmg_params_t* p, double Ue,
                                    double vd, double rd,
                                    double* XH, double* YH, double* NH);   /* §3.3 */
static inline void mmg_prop_(const mmg_params_t* p, double u, double wP,
                             double nps, double* XP, double* J, double* KT); /* §3.4 */
static inline void mmg_rudder_forces_(const mmg_params_t* p, double U, double u,
                                      double wP, double beta, double rd,
                                      double J, double KT, double nps,
                                      double delta_eff,
                                      double* XR, double* YR, double* NR);  /* §3.5 */

/* ---- Nomoto 等效桥接：小漂角线性化消去 v 导出的 (K,T)（§4.4） ----
 * 供 MMG 模式下增益标定与辨识观测通道使用；返回 false 表示线性化退化（U<=0 等）。 */
static inline bool mmg_nomoto_equivalent(const mmg_params_t* p, double U,
                                         double* K, double* T);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MMG_PLANT_H */
```

`mmg_plant_step_disturb` 的完整执行序列见 §4.4 与图 14；`mmg_params_kvlcc2` 的逐字段赋值见 §5 参数表。

### 4.2 与 `nomoto_plant.h` 的接口对照表

| 维度 | nomoto_plant.h | mmg_plant.h | 说明 |
|---|---|---|---|
| init 签名 | `init(self, K, T)` | `init(self, p, u0, nps)` | 参数对象化；服务工况入参 |
| reset 语义 | 状态清零 + `psi_=psi_0` | 同语义；另将 $u$ 置服务航速、位姿清零、诊断计数清零 | 保持 |
| step 返回值 | 推进后航向 deg | 同 | 保持 |
| step 参数 | `(cmd_deg, dt[, disturb_deg])` | 同签名 | 保持 |
| 状态单位 | 全 deg 制 | 内部 SI，对外经访问器 deg 制 | **新增**：访问器层 |
| 扰动注入 | `delta_eff = delta_act + disturb` | 同口径（进舵力链） | 保持 |
| 舵机 | 一阶惯性+双限幅（52-57 行） | 逐行移植 | 保持 |
| 航向归一化 | $(-180,180]$（65 行） | 同（内部 rad 归一化，出口 deg） | 保持 |
| 舵角/航向公开直读 | `plant.psi_` 等字段直读 | 禁止直读，改访问器 | **新增约束**（simulator 侧经分发助手） |
| 参数校验 | 无（调用方自理） | `mmg_params_validate()` + init 非法时显式拒绝并置故障 KVLCC2 | **新增**（对齐 `nomoto_identifier` 的 N-03 整改范式） |
| 性能特征 | 单拍微秒级 | 目标 ≤4× nomoto（§7.4 钉住） | 新增基准 |

### 4.3 模块架构

分发层采用"枚举标签 + 静态内联助手"而非函数指针表（虚表）：理由有三——其一，本仓库无动态分派先例，`simulator_valid_run_`/`simulator_control_step_` 等既有内部助手均为尾随下划线的静态内联函数，同构风格降低审查成本；其二，函数指针会阻碍内联展开，nomoto 路径的逐字节回归（§7.6）要求默认路径零开销零变化；其三，两植物分支在同编译单元内对编译器完全可见，标签分发经常量折叠后与原直调逐指令等价。

![](figures/fig13_mmg_kernel_arch.png)
<p align="center">图13：MMG 内核模块架构与数据流——simulator 七形态 runner 经植物分发层（plant_kind_t 标签）在 nomoto_plant（默认，零改动）与 mmg_plant 间切换；mmg_plant 内部按 舵机→舵力/桨/船体→合力消元→欧拉积分→状态寄存 组织，扰动在舵机输出后注入，状态经 sample_t 增列进入既有 CSV/可视化链</p>

分发层设计（`simulator.h` 内新增静态内联助手，尾随下划线表内部）：

```c
typedef enum { PLANT_NOMOTO = 0, PLANT_MMG = 1 } plant_kind_t;

/* simulator_t 新增字段（既有字段顺序与默认值不变，保证 nomoto 路径逐字节一致）：
 *   plant_kind_t plantKind;   —— 默认 PLANT_NOMOTO（simulator_init 内）
 *   mmg_plant_t  mmg;         —— MMG 植物实例                          */
static inline double simulator_plant_step_(simulator_t* self, double cmd,
                                           double dt, double disturb);
static inline double simulator_plant_psi_(const simulator_t* self);    /* deg */
static inline double simulator_plant_rate_(const simulator_t* self);   /* deg/s */
static inline double simulator_plant_rudder_(const simulator_t* self); /* deg */
static inline bool   simulator_plant_ext_(const simulator_t* self,
                                          double* u, double* v,
                                          double* x, double* y, double* nps);
```

各 runner 中 7 处推进点与状态直读点统一改经上述助手；`nomoto` 分支内联展开后与原调用逐指令等价（配合 §7.6 的逐字节回归验证）。

### 4.4 关键算法：单步执行序列与等效 $K/T$ 桥接

`mmg_plant_step_disturb` 单步执行序列如图 14（编号①~⑩与代码注释一一对应）。次序安排有一个非平凡约束：**舵机必须先于一切力模型更新**（步骤②），因为舵力链消费的是"本拍实际舵角"而非指令——这与 nomoto 路径的因果次序（52-57 行先于 60 行）严格一致；若贪图代码"整洁"把舵机移到力模型之后，等效引入一拍舵角延迟，交叉验证的 Z 形超越角会系统性偏大。

![](figures/fig14_step_seq.png)
<p align="center">图14：mmg_plant_step_disturb() 单步执行序列——①IO 换算 ②舵机 ③扰动叠加 ④运动学预处理（低速保护分支）⑤船体力 ⑥桨推力 ⑦舵力链 ⑧合力消元 ⑨欧拉积分 ⑩位姿积分与收尾</p>

**等效 $K/T$ 桥接推导**（MMG 模式下极点配置与辨识观测通道的名义值来源）：对小漂角线性化（$\beta\to0$、$x_G$ 耦合仅保留在惯量中），纵荡解耦，横荡-艏摇两方程为

$$
(m+m_y)\dot v=Y_v v+\big(Y_r-(m+m_x)U\big)r,\qquad
(I_{zG}+J_{zz}+x_G^2m)\dot r=N_v v+N_r r+N_\delta\,\delta
$$

其中 $N_\delta=-(x_R+a_Hx_H)\cdot\frac12\rho A_RU_R^2f_\alpha$（每弧度舵角，$U_R$ 取直航平衡点值）。记 $A=m+m_y$、$B=I_{zG}+J_{zz}+x_G^2m$、$c=Y_r-(m+m_x)U$、$D=Y_vN_r-N_vc$，消去 $v$ 得一阶 Nomoto 等效（推导细节：传递函数 $G(s)=r/\delta$ 取零频增益与 $T=T_1+T_2-T_3$ 近似）：

$$
K=\frac{Y_vN_\delta}{N_vc-Y_vN_r},\qquad
T=-\frac{Y_vB+N_rA}{D}+\frac{A}{Y_v}
$$

有量纲导数由 prime 值折算：$Y_v=Y_v'\cdot\frac12\rho L_{pp}dU$，$Y_r=Y_r'\cdot\frac12\rho L_{pp}^2dU$，$N_v=N_v'\cdot\frac12\rho L_{pp}^2dU$，$N_r=N_r'\cdot\frac12\rho L_{pp}^3dU$。**KVLCC2 L7 复算**（$U=1.172$ m/s，直航点 $U_R/U\approx1.456$）：$D'=-0.01596<0$，$K\approx0.21\ (1/s)$、$T\approx-22.6\ s$——**$T<0$ 表明 KVLCC2 为弱航向不稳定船**，现有 `pole_placement_ok`（`main.c:80-86`）会因 $K_p=\omega_n^2T/K<0$ 拒绝。因此 MMG 模式的闭环增益**不走极点配置默认路径**，改由 §6 场景矩阵中的标定增益给出（复算值仅作报告与单测包络钉住，见 §7.1 用例 `NomotoEquivalentEnvelope`）。

桥接函数的用途有三，按优先级排序：其一，为 fast 变体（稳定化后 $T>0$）提供极点配置输入，使 MMG 模式至少保留一条"辨识→配置"对照路径；其二，为 `--ident` 报告制输出提供名义真值参照；其三，阶段二导数辨识上线前，作为辨识器观测通道的过渡口径。它不进入任何控制律的实时路径，只在场景初始化时调用一次。

## 5. 参数集

### 5.1 KVLCC2 完整无量纲参数表

选取 KVLCC2 的理由（调研报告 §2.3）：SIMMAN 系列提交数最多的基准船型，Yasukawa–Yoshimura 2015 公开全套参数，且 shipmmg/pymaneuvering 两个开源实现都内置同船同参——意味着本仓内核的验收基准"参数、方程、参考轨迹"三者全部公开可查，无任何私有数据依赖。

数值与 shipmmg 测试夹具（`tests/test_mmg_3dof.py` 的 KVLCC2 L7 船模，参数源自 Yasukawa–Yoshimura 2015 公开值）逐项一致；适用工况为模型尺度设计点 $Fr\approx0.142$（$u_0=1.172$ m/s，与实船 15.5 kn 设计航速弗劳德相似），导数按该 $Fr$ 提取。

| 分组 | 字段 | 数值 | 说明 |
|---|---|---|---|
| 几何 | `Lpp / B / d` | 7.00 / 1.27 / 0.46 m | L7 船模（实船 $L_{pp}\approx320$ m） |
| 几何 | `nabla / x_G` | 3.27 m³ / 0.25 m | 排水体积 / 重心纵向坐标 |
| 几何 | `rho` | 1025 kg/m³ | 海水密度（夹具同值） |
| 质量 | `m` | $\rho\nabla$=3351.75 kg | 由几何算得 |
| 质量 | `I_zG` | $\rho\nabla(0.25L_{pp})^2$≈10265 kg·m² | 夹具同式 |
| 质量 | `mx / my / Jzz` | $m_x'$=0.022 / $m_y'$=0.223 / $J_{zz}'$=0.011 | prime 值乘 $\frac12\rho L^2d$ / $\frac12\rho L^4d$ 折算 |
| 桨 | `Dp / tP / wP0 / xP` | 0.216 m / 0.220 / 0.40 / −0.690 | $x_P'$ 无因次 |
| 桨 | `k0 / k1 / k2` | 0.2931 / −0.2753 / −0.1385 | $K_T$ 二次拟合 |
| 舵 | `AR / HR` | 0.0539 m² / 0.345 m | $\eta=D_P/H_R$=0.626 |
| 舵 | `tR / aH / xH / xR / lR` | 0.387 / 0.312 / −0.464 / −0.500 / −0.710 | $x_H',x_R',l_R'$ 无因次 |
| 舵 | `eps / kappa / gammaR_minus / gammaR_plus / f_alpha` | 1.09 / 0.50 / 0.395 / 0.640 / 2.747 | $\gamma_R$ 按 $\beta_R$ 符号分段 |
| 船体 | `R0` | 0.022 | 直航阻力系数 |
| 船体 | `Xvv / Xvr / Xrr / Xvvvv` | −0.040 / 0.002 / 0.011 / 0.771 | $X$ 导数 |
| 船体 | `Yv / Yr / Yvvv / Yvvr / Yvrr / Yrrr` | −0.315 / 0.083 / −1.607 / 0.379 / −0.391 / 0.008 | $Y$ 导数 |
| 船体 | `Nv / Nr / Nvvv / Nvvr / Nvrr / Nrrr` | −0.137 / −0.049 / −0.030 / −0.294 / 0.055 / −0.013 | $N$ 导数 |
| 舵机 | `tauS / ddotMax / dMax` | 0.3 s / 10 °/s / 35° | 沿用 nomoto 默认 |
| 工况 | `u0 / nps0 / uMin` | 1.172 m/s / 17.95 rps / 0.06 m/s | 夹具工况；$u_{\min}=0.05u_0$ |

### 5.2 fast/slow 压力测试变体构造方法

变体仅作控制器鲁棒性压力测试，不代表真实船型。之所以保留三档结构，是因为现有场景矩阵（`scenarios.h:85-92`）与 `--validate` 内置矩阵（`main.c:373-378`）都以"典型 + 快/慢边界"组织压力测试，MMG 模式若只有单一 KVLCC2，等于放弃了对控制器参数敏感面的覆盖。

构造原则：几何、桨、舵、舵机不变，只定向摄动船体线性导数，并用 §4.4 公式复算等效 $(K,T)$ 记录归档：

- **fast（更稳定、更快响应）**：$Y_v'\times1.15$、$N_v'\times0.75$、$N_r'\times0.85$——使 $D'>0$（航向稳定），等效 $T>0$ 且减小，可走极点配置路径作对照。
- **slow（更迟钝）**：$Y_v'\times0.90$、$N_r'\times1.30$——等效 $|T|$ 增大、响应变慢。

每个变体在 `mmg_params_kvlcc2_fast()/mmg_params_kvlcc2_slow()` 中实现，头部注释写明摄动因子与等效 $(K,T)$ 复算值；场景层与 nomoto 三档（`scenarios.h:85-92`）一一对应注册。变体的验收不追求物理逼真，只要求：参数校验通过、闭环门禁档判据满足、等效 $(K,T)$ 与注释复算值一致——三者共同防止"摄动随手一填"导致的不可复现场景。

## 6. `ar_sim` 集成细化

### 6.1 `--plant` 解析改动点（main.c）

解析改动遵循 `main.c` 既有的三条惯例：`take_val` 取值（拒绝 flag 形值，43-57 行）、非法值即退出码 2、帮助文本与解析行为同步更新。共四处改动点：

1. `print_help`（21-41 行）新增一行：`--plant <name>     选择被控对象 nomoto|mmg（默认 nomoto）`。
2. 解析主循环在 144 行 `--dist` 分支后插入：

```c
        else if (strcmp(a, "--plant") == 0) {
            if (!take_val(argc, argv, &i, "--plant", &v)) { print_help(); return 2; }
            if (strcmp(v, "nomoto") == 0) plantKind = PLANT_NOMOTO;
            else if (strcmp(v, "mmg") == 0) plantKind = PLANT_MMG;
            else { fprintf(stderr, "INVALID: --plant 仅支持 nomoto|mmg\n"); return 2; }
        }
```

3. 各形态分支在 `simulator_init` 后注入 `sim.plantKind = plantKind;`；`--validate` 的覆盖拒绝清单（362-366 行）**不加入** `--plant`（允许），MMG 模式跑 §6.2 的专用矩阵。
4. MMG 模式跳过 `pole_placement_ok` 门槛（80-86 行）（等效 $T<0$ 会被误拒，见 §4.4）；`--K/--T` 覆盖在 MMG 模式打印警告并忽略（辨识度量口径见 §6.2）。

### 6.2 场景兼容矩阵（七形态 × 两植物）

矩阵的设计基调是"**能跑的全跑、依赖辨识闭环的明确拒绝**"。拒绝而非假跑的理由：`--trial/--esc/--tune` 的 PASS 判据建立在"辨识收敛 → 极点配置基线"之上，MMG 模式下等效 $T<0$ 使该链断裂（§4.4），强行运行只会产出看似合理实则无意义的增益轨迹，污染 `sim_results/` 图库的可信度。显式拒绝（退出码 2 + 文案）把"不支持"变成可测试的行为（`MmgRejectsTunerModes` 用例钉住），阶段二解锁时删除对应分支即可。

| 形态 | nomoto（默认，不变） | mmg | MMG 模式 PASS 判据 |
|---|---|---|---|
| `--all/--scenario` | 沿用 | KVLCC2 typical/fast/slow 三档 | **门禁档**：数值有限 + 完成 + 限幅生效；**性能档**（超调/调节时间等）只记录不设门限，待标定成熟后升档 |
| `--validate` | 内置 4 工况矩阵 | 专用矩阵：三档 × 扰动 on/off | 同上门禁档 + 植物单拍耗时 <5000 μs（新增测量点，§7.4） |
| `--ident` | $\vert \hat K-K\vert $<0.05 等 | 允许运行 | 报告制：打印等效 $\hat K/\hat T$ 观测值，容差判据 N/A（辨识器物理门限拒负 $T$，阶一段不闭环） |
| `--trial` | applied + ≤25% | **v1 拒绝**（退出码 2 + 提示） | 依赖"辨识→极点配置"闭环，阶段二解锁 |
| `--esc` | 辨识+基线+移动 | **v1 拒绝** | 同上 |
| `--tune` | 收敛判据 | **v1 拒绝** | 同上 |
| `--maneuver ×6` | completed+maxRudder≤36 | 全部支持 | 判据与模型无关，直接沿用（444 行） |

拒绝实现方式：三个分支入口检查 `plantKind != PLANT_NOMOTO` 时 `fprintf(stderr, "INVALID: --trial/--esc/--tune 在 MMG 模式属阶段二范围\n"); return 2;`，并配 CLI 回归用例钉住。

### 6.3 CSV 增列方案

1. `sample_t`（`simulator.h:45-51`）末尾追加 `double u, v, x, y, nps;`；nomoto 路径各 runner 填样点处补 `0.0`（内存占位，不写出）。
2. `simulator_export_samples_csv_`（414-436 行）增加 `plant_kind_t kind` 形参：NOMOTO 时表头与行格式与现状**逐字节一致**；MMG 时表头改为 `index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode,u,v,x,y,nps`，行末追加 5 个 `%.17g`。两个导出入口（439-448 行）透传 `self->plantKind`。
3. tune CSV 通道（991 行起）阶段一不动。
4. 采样填充点统一经 `simulator_plant_ext_()` 取扩展状态（§4.3），nomoto 分支写 0。

### 6.4 工具链适配改动点

- `plot_sim.py` / `animate_sim.py`：参考分支保留旧列解析；高速目标分支必须显示权威模型的实际轨迹、速度、横摇/纵倾、侧向加速度和越界状态，纳入 §7.7 门槛。
- `esc_monitor.py` / `tuner_debug_*`：只消费既有遥测列，零改动。
- `control/tools/tests/`：新增 `test_plot_tools.py` 用例一条——MMG 16 列 CSV 可被 `plot_sim.load_csv` 正常加载且指标计算不受影响（门禁内）。

## 7. 测试计划

测试体系分四层组织：gtest 模块单测（§7.1）、交叉验证门禁（§7.2）、ctest/CI 集成（§7.3）、专项基准（§7.4~§7.6）。层与层之间不互相替代：单测检查算术与契约，交叉实现检查一致性；物理有效性仍需目标船独立试验数据；交叉验证过了也不免除单测，因为它是回归期唯一按提交粒度运行的细粒度网。

### 7.1 新增 gtest 用例清单

用例分三层：模块算术层（手算可核对）、动力学行为层（有界性/量级）、契约层（复位/IO/性能）。设计取向与 `test_nomoto_identifier.cpp` 的既有范式一致——用确定性激励驱动、判据用显式数值包络，不搞"能跑就行"的烟雾断言；`StraightRunBounded` 故意只判有限性而不判航向保持，因为 KVLCC2 是弱航向不稳定船（§4.4），开环直航本就会缓慢漂离，把它写成"稳定性"断言是自欺。

新测试文件 `control/tests/test_mmg_plant.cpp`（登记进 `tests/CMakeLists.txt:15-26` 的 `AR_TEST_SOURCES`；头注写明被测对象与本方案章节溯源，风格对齐 `test_nomoto_identifier.cpp`）：

| 用例名 | 目的 | 激励 | 判据 |
|---|---|---|---|
| `MmgPlant.ParamsKvlcc2MatchFixture` | 参数集正确性 | `mmg_params_kvlcc2` | 逐字段 == §5.1 表（含折算后 `mx/my/Jzz` 容差 1e-12 相对） |
| `MmgPlant.ParamsValidateRejectsBad` | 参数校验 | NaN/负 Lpp/零舵面积等 | `mmg_params_validate` 返回 false；init 显式报错、置 fault 并禁止推进，不静默回退 KVLCC2 |
| `MmgPlant.ServoMatchesNomotoBitwise` | 舵机移植保真 | 相同舵角序列 | 与 `nomoto_plant` 舵机输出逐位一致（同 init 默认值） |
| `MmgPlant.HullForceHandCalc` | 船体模块 | 给定 $(v',r')$ 网格点 | $X_H/Y_H/N_H$ 与手算值相对误差 <1e-12 |
| `MmgPlant.PropThrustEquilibrium` | 桨模块 | 直航 $n_P=17.95$ | $u$ 收敛到平衡点（$\dot u\to0$，残差 <1% 推力尺度） |
| `MmgPlant.RudderLinearSlope` | 舵力模块 | $\delta=\pm1°$ 小舵角 | $N_R$ 符号与 $\delta$ 一致（+$δ$→+$N_R$）、量级与 $N_\delta$ 解析值偏差 <5% |
| `MmgPlant.StraightRunBounded` | 直航数值性 | $\delta=0$、300 s | 全程有限；$\lvert\psi\rvert$ 漂离缓慢（弱不稳定船，记录不门禁） |
| `MmgPlant.TurningCircleBounded` | 旋回数值性 | 35° 恒舵、600 s | 全程有限；定常 $r'\in[0.2,1.0]$；航向累计 ≥360° |
| `MmgPlant.ResetSemantics` | 复位语义 | 运行后 reset | 状态=服务初值、参数不变、诊断计数清零 |
| `MmgPlant.DisturbInjectionPath` | 扰动路径 | 常值 disturb | 等效于同值舵角偏移（$\delta_{\text{eff}}$ 口径） |
| `MmgPlant.LowSpeedGuard` | 低速奇异 | $u_0$ 置 $10^{-6}$、$n_P$ 置 0 | 各分支输出有限，无 NaN/Inf |
| `MmgPlant.NomotoEquivalentEnvelope` | 桥接推导 | KVLCC2 参数、$U=u_0$ | $K\in[0.15,0.28]$ 1/s、$T\in[-30,-15]$ s（§4.4 复算包络） |
| `MmgPlant.SingleStepRuntimeBudget` | 性能 | 10 万拍循环 | 单拍均值 ≤4× nomoto 单拍实测（同机同编译） |
| `MmgPlant.IoUnitConventions` | IO 口径 | 已知舵角/航向 | step 返回 deg、访问器 deg 制与内部 SI 换算一致 |

`test_sim_cli.cpp` 追加（风格沿用现有 `SimCliExitCode` 套件）：

| 用例名 | 目的 | 判据 |
|---|---|---|
| `SimCliExitCode.PlantFlagParses` | `--plant nomoto/mmg` 解析 | 短仿真退出码非 2 |
| `SimCliExitCode.PlantFlagRejectsUnknown` | `--plant bogus` | 退出码 2 |
| `SimCliExitCode.MmgRejectsTunerModes` | MMG 下 `--trial/--esc/--tune` | 退出码 2（§6.2） |

`control/tools/tests/test_plot_tools.py` 追加 1 条（MMG 16 列兼容，见 §6.4）。

### 7.2 交叉验证流程（shipmmg / pymaneuvering，分指标数值预算）

交叉验证用于检查同方程、同参数下的实现一致性，不能单独证明物理正确性。选 shipmmg 为首要参考，pymaneuvering 作为额外交叉检查；记录版本、坐标与单位、初始状态、舵角/舵机输入及积分设置。目标船验证必须另用独立数据。

**参考数据生成（环境搭建）**：

```bash
python3 -m venv .venv-shipmmg
.venv-shipmmg/bin/pip install shipmmg numpy pandas
.venv-shipmmg/bin/python control/tools/gen_shipmmg_ref.py   # 生成参考 CSV（离线产物，入库 sim_results/ 或 tools/tests/data/）
```

`gen_shipmmg_ref.py` 内容要点：按 shipmmg 夹具参数（与 §5.1 同表）调用 `zigzag_test_mmg_3dof`（10°/10°、20°/20°）与 `simulate_mmg_3dof`（35° 恒舵旋回，$n_P$=17.95 rps、$u_0$=1.172 m/s），输出 `ref_zigzag1010.csv / ref_zigzag2020.csv / ref_turn35.csv`（列：t,u,v,r,x,y,psi,delta）。

**本仓侧工况**：新增开环 runner `simulator_run_mmg_xcheck_()`（IMO 序列直驱舵机，不进控制器——旋回=恒舵角；Z 形=航向越限换舷的标准序列），CLI 形态 `--xcheck zigzag10|zigzag20|turn35`（仅 MMG 模式可用），输出同列 CSV。

**对比脚本** `control/tools/cross_check_mmg.py` 草案：

```python
# 读取两侧 CSV，按固定版本的分指标绝对/相对数值容差判定
# 旋回：A_d（ψ 转 90° 时纵向进距）、D_T（ψ 转 180° 时横向距）、D_s（定常直径）、r_steady
# Z 形：第一/第二超越角（ψ 过零后峰值超出换舷航向的部分）
# 判定：abs(ours-ref) <= atol + rtol*abs(ref)；容差须先按步长收敛确定并固定
# 同时报出 ψ(t)/r(t) 误差、参数/参考版本及有效域状态；缺数据不得记 PASS
```

**指标容差依据**：先对齐坐标、输入和采样，再通过 §3.8 的步长收敛确定每项 atol/rtol；参考量近零时使用绝对容差。SIMMAN 的船模预报散布不是同方程实现误差标准，原 15% 上限不再采用。不得用放宽容差掩盖积分未收敛、坐标或执行器口径不一致。

旋回指标的量取口径需在脚本中写死：$A_d$ 为 $\psi$ 自转舵起转过 90° 时沿初始航向的位移；$D_T$ 为转过 180° 时垂直初始航向的位移；$D_s$ 取末 60 s 轨迹拟合圆直径；$r_{steady}$ 取末 60 s 均值。Z 形超越角量取：第一/第二超越角分别为首次/二次换舷后 $\psi$ 峰值超出换舷航向值的部分。所有量取函数在 `cross_check_mmg.py` 内实现并配自测（对人工构造的解析圆轨迹复算 $D_s$），防止"门禁脚本本身没测过"。

### 7.3 ctest 与 CI 接入

- `control/sim/CMakeLists.txt` 24-38 行追加注册：`sim_mmg_validate`（`ar_sim --plant mmg --validate`）、`sim_mmg_maneuver_zigzag`（`ar_sim --plant mmg --maneuver zigzag`）、`sim_mmg_xcheck`（`ar_sim --plant mmg --xcheck zigzag10`，参考数据缺失时正式验收 FAIL；开发环境可显式 SKIP 但不计通过）；TIMEOUT 与既有对齐 120 s。
- 交叉验证依赖固定版本参考数据。开发者可显式选择跳过并记录未验证状态；正式 CI/阶段验收必须执行，缺环境或参考数据应失败，不能以 SKIP + exit 0 产生通过结论。
- `tuner_debug_accept.py`（49 PASS）与 tools 单测（60/60）属"零改动验证"：本次不动其被测对象，运行结果必须保持原值，作为回归证据写进阶段一验收报告。

### 7.4 性能基准

`run_validation` 现有耗时测量点只测控制律。参考分支分别记录控制与植物耗时，原 4× Nomoto 和合计 <5000 μs 只作开发机预算；目标硬件另测输入、滤波、控制、监督和输出全链路的最大耗时/抖动，HIL 模型按自身步长验证。均值测试不能替代最坏工况时序。

### 7.5 低速边界回归

`LowSpeedGuard` + `--xcheck` 低速工况（$u_0$ 减半）各跑一次；判据：有限输出 + `betaOverflow_` 计数正确累加 + 无时长内发散。

### 7.6 零改动回归（nomoto 路径逐字节一致）

这是阶段一所有重构类改动（K8/K9/K10）的总验收。逐字节比对的依据：CSV 以 17 位有效数字写出（`simulator.h:425-427` 行 `%.17g`），任何浮点运算次序变化都会在 diff 中显形；反之 diff 为空即证明分发层重构对默认路径零影响。

重构分发层后，`--plant nomoto`（默认）下 `sim_results/` 基线 CSV 重跑并与当前基线做 `diff` 逐字节比对（50 Hz `%.17g` 输出对浮点运算顺序敏感，任何指令级变化都会暴露）；ctest 基线 204/206 不劣化。

### 7.7 高速目标分支的必要门槛

| 门槛 | 要求 |
|---|---|
| 数据与模型 | 目标船、推进形式、速度/载荷/姿态有效域齐备；4-DOF 加准静态姿态或必要 6-DOF 经独立数据验证 |
| 参数与数值 | 不缩放油船冒充游艇；步长收敛、越界标志、参数非法拒绝和单位一致性通过 |
| 受限控制 | 覆盖航向保持、平滑参考、跨速度基线切换；PD、机动和辨识输出均受统一包络约束 |
| 故障与时序 | 数据过期/异常、执行器饱和/失配、告警接管和目标硬件 HIL 通过 |
| 分阶段实船验证 | 从低速/过渡到 30 kn 边界，再到更高获准速度；先前阶段通过才升速 |

具体指标和速度矩阵见[高速设计约束](../高速游艇30节以上设计约束.md)。KVLCC2 用例全部通过也只能关闭参考实现任务；缺目标船数据时，高速交付仍为待验证。

## 8. 任务分解

排期原则：模块开发（K1~K6）按"参数→舵机→三力→方程"的依赖序推进；集成（K8~K10）在内核行为锁定后启动，避免接口反复；验证资产（K11~K13）与文档（K16）尽量并行。每张卡的"验收方法"都能在 §7 找到对应门禁，不允许存在"完成但没有客观验收"的卡。

任务卡（编号/标题/改动文件/内容要点/验收方法/预估人日/依赖）：

| # | 标题 | 改动文件 | 内容要点 | 验收方法 | 人日 | 依赖 |
|---|---|---|---|---|---|---|
| K1 | 骨架与参数集 | `control/sim/mmg_plant.h`（新） | 三结构体 + init/reset + `mmg_params_kvlcc2` + validate | 编译过；`ParamsKvlcc2MatchFixture`、`ParamsValidateRejectsBad` 过 | 1.5 | — |
| K2 | 舵机移植与 IO 换算 | 同上 | 舵机段逐行移植 + deg↔rad 边界 | `ServoMatchesNomotoBitwise`、`IoUnitConventions` 过 | 1.0 | K1 |
| K3 | 船体模块 | 同上 | §3.3 三式 | `HullForceHandCalc` 过 | 1.5 | K1 |
| K4 | 桨模块 | 同上 | §3.4（$w_P$ 修正、$J$、$K_T$、$X_P$） | `PropThrustEquilibrium` 过 | 1.0 | K1 |
| K5 | 舵力模块 | 同上 | §3.5 全链（$\gamma_R$ 分段、保底式） | `RudderLinearSlope` 过 | 1.5 | K4 |
| K6 | 运动方程消元与积分 | 同上 | §3.2 显式解 + 欧拉/位姿积分 + 低速保护 + 有限性回滚 | `StraightRunBounded`、`TurningCircleBounded`、`LowSpeedGuard` 过 | 2.0 | K3,K5 |
| K7 | 模块级单测第一梯队 | `control/tests/test_mmg_plant.cpp`（新）、`tests/CMakeLists.txt` | §7.1 前 12 条用例 | 全绿（Release+ASan 双链） | 2.0 | K2~K6 并行收尾 |
| K8 | simulator 植物抽象 | `control/sim/simulator.h` | `plant_kind_t` + 分发助手 + 7 处推进点/直读点改造 | nomoto 逐字节回归（§7.6） | 2.0 | K6 |
| K9 | CLI `--plant` 与场景矩阵 | `control/sim/main.c` | §6.1 四点 + §6.2 拒绝分支 | `PlantFlag*`、`MmgRejectsTunerModes` 过 | 1.0 | K8 |
| K10 | CSV 增列 | `control/sim/simulator.h`、工具测试 | §6.3 四点 | 16 列兼容用例过；nomoto CSV 逐字节一致 | 1.0 | K8 |
| K11 | `--xcheck` 开环 runner | `control/sim/simulator.h`、`main.c` | IMO 序列直驱（旋回/Z 形） | 三工况 CSV 产出、序列正确 | 1.5 | K6 |
| K12 | 交叉验证环境 | `control/tools/gen_shipmmg_ref.py`（新） | venv + 参考数据生成 | 参考 CSV 三份落盘 | 1.0 | —（可并行） |
| K13 | 对比脚本与门禁 | `control/tools/cross_check_mmg.py`（新）、`sim/CMakeLists.txt` | §7.2 指标 + §7.3 注册 | 分指标数值预算通过；正式验收缺基准失败 | 1.5 | K11,K12 |
| K14 | 桥接与增益标定 | `mmg_plant.h`、`scenarios.h`（或新 mmg 场景表） | §4.4 公式实现 + 三档闭环增益标定 | `NomotoEquivalentEnvelope` 过；三档闭环门禁档 PASS | 1.5 | K6,K8 |
| K15 | 性能与低速回归 | `simulator.h`（测量点）、测试 | §7.4/§7.5 | 单拍 ≤4×；低速回归过 | 0.5 | K9 |
| K16 | 文档同步 | `control/控制算法开发文档.md`、`控制算法代码说明文档.md`、`CONTEXT.md` | §10.2 增 MMG 段落与矩阵行、术语增补 | 评审通过 | 0.5 | K13 |

参考实现合计 **21.5 人日**，与实现流程文档阶段一"约 20 人日"对齐（修正说明：+1.5 人日主要在交叉验证环境/门禁（K12/K13）与桥接标定（K14）——流程文档未单列这两项的细化成本，此处按实际拆分修正）。

**关键路径**：K1→K2→K3/K5→K6→K8→K9→（K15）；**可并行**：K4 与 K3/K5 并行，K7 与 K3~K6 收尾并行，K12 全程独立并行，K11 在 K6 后即可与 K8 并行。

高速新增任务另行估算：目标船资料与独立验证集、姿态/推进模型、参数有效域、控制包络与切换、HIL、逐级海试。上述 21.5 人日不包含这些工作，不作为高速交付周期。

## 9. 风险与对策

参考实现重点防止单位、符号、状态定义和集成回归错误。对 30 kn 以上目标，主要新增风险是模型结构失配、滑行姿态/横摇耦合缺失、执行器能力误判和旧基线跨速度复用；这些不能仅靠 KVLCC2 对拍或参数微调排除。

| 风险 | 机理 | 缓解 | 触发回退 |
|---|---|---|---|
| 低速奇异 | $1/U$、$1/n_P$、$1/J$ 病态 | §3.7 四重保护 + `LowSpeedGuard` 门禁 | 出现 NaN 即回滚本步并置 `fault_`（runner FAIL 可见） |
| 参数缺省/量纲错误 | prime↔SI 折算错一位即全错 | `mmg_params_kvlcc2` 逐字段单测钉住（K1）；`HullForceHandCalc` 手算网格复核；init 非法时显式拒绝并置故障 | 任一算术用例失败即停线排查，不带病合入 |
| 积分稳定性 | 欧拉 dt=0.02 对快变体余量缩小 | fast/slow 变体入门前复算最快时间常数；§3.8 记录 RK2 升级点 | 变体数值毛刺→该变体暂停，查积分器 |
| 交叉验证环境差异 | RK45 变步长 vs 欧拉定步长；shipmmg 舵角由 CubicSpline 直驱无舵机动态；$v$ 状态定义（重心 vs 船中） | 本仓 `--xcheck` 用开环直驱对齐激励口径；统一输入并做步长收敛，分指标数值容差；状态定义在 §1 已统一 | 个别指标超差先查符号/单位，再评积分器；仍超差则容差按指标逐项评审（不整体放水） |
| 航向不稳定船闭环 | KVLCC2 等效 $T<0$，极点配置门槛误拒 | MMG 模式跳过门槛 + 标定增益路径（§4.4/§6.1） | 标定不收敛时 MMG 场景只保留门禁档判据 |
| 既有 ctest 两项性能失败 | `sim_all`/`sim_validate` 既有门限失败 | **处置口径：不擅动**——本任务不改指标口径与门限；MMG 冒烟独立注册，nomoto 基线逐字节回归 | 若 nomoto 基线变化，先回退本任务改动再排查 |
| 工具链回归 | CSV 增列波及绘图/监测 | 增列只追加、nomoto 写出不变；16 列兼容用例入门禁 | 任一既有工具失败即回退增列写法（改侧车文件） |

## 10. 附录

### 10.1 章节对照

| 本文档 | 调研报告 | 实现流程文档 |
|---|---|---|
| §1 术语/prime 体系 | §2.1 | §4.1 |
| §3 方程集 | §2.1–§2.2 | §4.1 |
| §5 参数集 | §2.3 | §4.2 |
| §6 集成细化 | §3.7（链路复用） | §4.3 |
| §7 测试计划 | §2.4（SIMMAN 量级）、§4.5 | §4.5 验证门 |
| §8 任务分解 | — | §9 里程碑 |
| §9 风险 | §4.1（误差来源） | §8 风险表 |

### 10.2 参考来源

1. Yasukawa H, Yoshimura Y. Introduction of MMG standard method for ship maneuvering predictions. J. Mar. Sci. Technol. 20(1):37–52, 2015.
2. ShipMMG. shipmmg: MMG 标准模型 Python 实现（方程实现与 KVLCC2 L7 参数同源基准）. https://github.com/ShipMMG/shipmmg
3. nikpau. pymaneuvering: MMG + Abkowitz 操纵仿真（第二交叉基准）. https://github.com/nikpau/pymaneuvering
4. 本目录：《船舶MMG模型仿真可视化与模型精度优化调研报告.md》《MMG升级实现流程文档.md》
5. 仓库内：`control/sim/nomoto_plant.h`、`control/sim/simulator.h`、`control/sim/main.c`、`control/sim/scenarios.h`、`control/C语言移植修改记录.md`、`CONTEXT.md`
