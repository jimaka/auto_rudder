# 船舶MMG模型仿真可视化与模型精度优化方案调研报告

> 调研日期：2026-10-22。
> 调研范围：MMG（Manoeuvring Mathematical Model Group）船舶操纵运动模型的模型体系、仿真可视化技术路线、模型精度优化方法（参数辨识、数据获取、结构改进、验证与不确定性量化），并结合本仓库自动舵仿真平台现状给出选型建议。
> 文中 `[n]` 引用对应第 7 章"参考来源"清单。

## 1. 引言

船舶操纵运动仿真是自动舵控制算法开发、操纵性预报与船员训练的共同技术底座。本项目（auto_rudder）已建成功能完整的自动舵仿真平台：仿真内核为 Nomoto 一阶响应模型 $T\dot r+r=K\delta$（K/T 三档船参硬编码）叠加舵机一阶惯性与风浪扰动，配套七形态仿真场景（`ar_sim`）、Python 离线可视化链（plot_sim.py / animate_sim.py / plot_convergence.py）、RLS 在线辨识与 ESC 自动调参工具链，以及单文件 Web 调试 UI——即"Nomoto 基线 + 完整可视化/辨识工具链"的工程格局。Nomoto 模型只有两个参数，本质上是"舵角→艏向"通道的线性低阶近似，无法表达横荡、船-桨-舵干涉、大舵角非线性等真实操纵物理，已成为进一步提升仿真逼真度与控制器验证深度的瓶颈。

MMG 模型是当前国际船舶操纵性预报的事实标准。它由日本拖曳水池会议（JTTC）"操纵运动数学模型研讨组"于 1977 年以《MMG 报告 I–IV》首次提出[2]，2015 年由 Yasukawa 与 Yoshimura 整理为"MMG 标准方法"后成为全球引用最多的操纵建模基准[1]。其核心思想是把船体、螺旋桨、舵三个部件的水动力分别建模再叠加，每个参数都有明确物理意义，因而既可部件级标定、也可部件级替换，天然适合作为自动舵仿真内核的升级目标。本仓库既有调研（docs/ship_energy_research）已将 MMG 列为 MPC 控制方案的目标模型，并明确"Nomoto 辨识是 MMG-MPC 的前置能力"的技术路线判断。

本报告的调研目的有三：第一，系统梳理 MMG 模型体系（方程、模块、扩展、验证基准），为仿真内核从 Nomoto 升级为 MMG 提供可直接落地的数学蓝本；第二，全景调研船舶操纵仿真的可视化技术路线（时域出图、三维视景、Web 数字孪生、实时/人在环），并对照本项目已有可视化链给出定位；第三，系统调研模型精度优化的各类方案（参数辨识、数据获取、结构改进、验证与不确定性量化），形成面向本项目的分阶段选型建议。报告第 2 章介绍 MMG 模型体系，第 3 章调研仿真可视化方案，第 4 章调研精度优化方案，第 5 章给出方案对比与本项目选型路线，第 6 章归纳全部调研方案的种类清单。

## 2. MMG 模型体系

### 2.1 模型架构与坐标系

MMG 的核心假设是模块化（分离型）分解：作用在船上的水动力与力矩按物理来源分解为**船体（H）、螺旋桨（P）、舵（R）**三个模块，并显式计入三者间的流体干涉[1][2]：

$$
X = X_H + X_P + X_R,\qquad
Y = Y_H + Y_P + Y_R,\qquad
N = N_H + N_P + N_R
$$

单桨船常取 $Y_P=N_P\approx 0$；风、浪、流、拖轮等外部扰动可作为附加模块叠加[8][9]。与 Abkowitz 把全船受力对状态量做整体 Taylor 展开的"整体型"路线[3]相比，MMG 各部件模型可独立标定（敞水试验、舵力试验、拘束模试验）、参数物理意义明确、更换桨/舵时只需替换对应模块，外推能力也更好。SIMMAN 2008 研讨会对两类模型的盲测对比未能判定优劣，但同时指出整体型"全局系统方法对数学模型（导数）的选择非常敏感"[10]——这正是工程界普遍选择 MMG 作为仿真骨架的原因之一；中文研究亦从操纵性能提升角度系统分析了 MMG 分离建模的作用机制[17]。

![](figures/fig01_mmg_structure.png)
<p align="center">图1：MMG 模块化建模架构——船体/螺旋桨/舵三分量叠加与船-桨-舵干涉关系</p>

坐标系方面，MMG 标准记号（Yasukawa–Yoshimura 2015 体系[1]）采用两套坐标系：**空间固定坐标系** $o_0-x_0y_0z_0$（北-东-地）用于描述航迹，**船体水平固定坐标系** $o-xyz$ 原点取船中（midship）、$x$ 向艏、$y$ 向右舷、$z$ 向下，随船平动与回转但不随横摇/纵摇翻转。状态量为纵荡速度 $u$、船中横荡速度 $v_m$、艏摇角速度 $r=\dot\psi$；控制量为桨转速 $n_P$ 与舵角 $\delta$。合速度 $U=\sqrt{u^2+v_m^2}$，漂角 $\beta=\arctan(-v_m/u)$。运动学关系为：

$$
\dot p = R(\psi)\,\xi,\quad
R(\psi)=\begin{pmatrix}\cos\psi&-\sin\psi&0\\ \sin\psi&\cos\psi&0\\0&0&1\end{pmatrix},\quad
\xi=(u,v_m,r)^{\top}
$$

模型参数按 prime 体系无因次化：力除以 $\tfrac12\rho L_{pp}dU^2$，力矩除以 $\tfrac12\rho L_{pp}^2dU^2$，角速度取 $r'=rL_{pp}/U$。

![](figures/fig02_mmg_coords.png)
<p align="center">图2：MMG 坐标系定义——空间固定系 $o_0-x_0y_0z_0$ 与船体水平固定系 $o-xyz$，以及漂角 $\beta$、舵角 $\delta$ 的几何关系</p>

三自由度刚体动力学给出纵荡/横荡/艏摇三个运动方程（含重心偏离船中 $x_G$ 的耦合项）[1]：

$$
\boxed{
\begin{aligned}
(m+m_x)\dot u - (m+m_y)\,v_m r - x_G m r^2 &= X_H + X_P + X_R\\
(m+m_y)\dot v_m + (m+m_x)\,u r + x_G m\dot r &= Y_H + Y_P + Y_R\\
(I_{zG}+x_G^2 m+J_{zz})\dot r + x_G m(\dot v_m + u r) &= N_H + N_P + N_R
\end{aligned}}
$$

其中 $m$ 为船体质量，$m_x, m_y$ 为纵/横荡附加质量，$I_{zG}$ 为过重心竖轴的惯量矩，$J_{zz}$ 为艏摇附加惯量矩。左端质量阵写成矩阵形式即仿真内核的标准状态空间表达 $\dot\xi = M^{-1}(F(\xi,\delta,n_P)+\text{离心力项})$。肥大型船的附加质量量级约为 $m_x'\approx 0.01$、$m_y'\approx 0.17$、$J_{zz}'\approx 0.01$（实船无因次值）[13]。值得注意的是，本仓库当前使用的 Nomoto 一阶模型 $T\dot r+r=K\delta$ 正是上述第三式在"小漂角、线性化、消去 $v_m$"后的低阶近似，其 $K$、$T$ 可由 MMG 线性导数解析导出——这意味着从 Nomoto 升级到 MMG 是"恢复被消去的物理"，而非更换不相干的模型体系。

### 2.2 模块建模细节

**船体水动力**取为 $v_m'$、$r'$ 的三阶多项式（MMG 标准形式[1]）：

$$
\begin{aligned}
X_H' &= -R_0' + X_{vv}'v_m'^2 + X_{vr}'v_m'r' + X_{rr}'r'^2 + X_{vvvv}'v_m'^4\\
Y_H' &= Y_v'v_m' + Y_r'r' + Y_{vvv}'v_m'^3 + Y_{vvr}'v_m'^2r' + Y_{vrr}'v_m'r'^2 + Y_{rrr}'r'^3\\
N_H' &= N_v'v_m' + N_r'r' + N_{vvv}'v_m'^3 + N_{vvr}'v_m'^2r' + N_{vrr}'v_m'r'^2 + N_{rrr}'r'^3
\end{aligned}
$$

物理量还原时乘 $\tfrac12\rho L_{pp}dU^2$（力）或 $\tfrac12\rho L_{pp}^2dU^2$（力矩）。其中 $R_0'$ 为直航阻力系数；线性导数 $Y_v',N_v',Y_r',N_r'$ 决定航向稳定性，三阶项决定大舵角旋回等非线性行为。导数由斜拖试验（OTT）与回转臂试验（CMT）最小二乘拟合，或由 CFD 虚拟拘束模试验获得。多项式奇偶性有明确约束：$X_H'$ 以偶项为主，$Y_H',N_H'$ 以奇项为主。

**螺旋桨推力**采用经典的 $J$–$K_T$ 体系：

$$
X_P = (1-t_P)\,T,\qquad
T = \rho n_P^2 D_P^4 K_T(J_P),\qquad
J_P = \frac{u(1-w_P)}{n_P D_P},\qquad
K_T(J_P) = k_2J_P^2 + k_1J_P + k_0
$$

$t_P$ 为推力减额系数（典型值 0.08–0.22），$K_T$ 多项式系数由桨敞水特性曲线拟合。操纵中桨盘伴流随来流角变化，MMG 标准修正为 $\frac{1-w_P}{1-w_{P0}} = 1+(1-e^{-C_1|\beta_P|})(C_2-1)$，其中 $\beta_P=\beta-x_P'r'$ 为桨盘几何来流角[1]。

**舵力模型**是"舵升力 + 船舵干涉"结构，也是 MMG 区别于经验公式法的关键：

$$
\boxed{
\begin{aligned}
X_R &= -(1-t_R)F_N\sin\delta\\
Y_R &= -(1+a_H)F_N\cos\delta\\
N_R &= -(x_R+a_Hx_H)F_N\cos\delta
\end{aligned}}
$$

舵正法向力 $F_N = \frac12\rho A_R U_R^2 f_\alpha\sin\alpha_R$，升力梯度用 Fujii–Tsuda 公式 $f_\alpha = \frac{6.13\Lambda}{\Lambda+2.25}$ 估算（$\Lambda$ 为舵展弦比）；舵来流速度 $u_R$ 计入桨尾流加速（$\varepsilon,\kappa,\eta$ 三个经验系数），来流角 $\alpha_R\approx\delta-\gamma_R\beta_R$ 计入船体尾流整流（$\gamma_R$ 左右舷不对称、分段取值）。三个船-舵干涉系数 $t_R,a_H,x_H$ 的物理图像为：操舵产生舵升力 $F_N$，其横向分量经 $(1+a_H)$ 放大（船舵干涉在船体上诱导附加侧力）、纵向分量经 $(1-t_R)$ 折减、转船力矩由舵力臂 $x_R$ 与附加侧力臂 $a_Hx_H$ 合成。**这三个系数是实船尺度效应最敏感、最难确定的参数**，常需实船数据微调[13]。

### 2.3 扩展与标准船型

标准 3-DOF MMG 之外，业界已形成一整套扩展体系，应对更复杂的物理场景：

- **4-DOF 横摇耦合**：高 $Fn$、低 $\overline{GM}$ 船（集装箱船、汽车滚装船）旋回中横倾显著，横摇通过改变水线面型线与直接附加横倾力矩反作用于操纵性；SIMMAN 2008 已明确指出"对低 GM 船必须计入第 4 自由度"[10]。4-DOF 模型在 3-DOF 方程上增加横摇方程，船体横摇力矩近似为横荡力乘垂向作用点 $K_H=z_H\cdot Y_H$，水动力导数表达为横倾角的函数[4]。折中方案"3+1DOF"先解 $(u,v,r)$ 再静平衡解 $\phi$：KVLCC2 类高 GM 船 3-DOF 已足够，而 KCS 类低 GM 船的帆诱导阻力预报在 3-DOF 与 4-DOF 间相差可达一倍（9.8%→20.3%）[16]。
- **大漂角与低速/港内**：标准 MMG 多项式船体力由 $|\beta|\le 20^\circ$ 的试验拟合，超出此范围误差增大；大漂角下船体横向力由横流阻力（cross-flow drag）主导，非线性显著增强，襟翼舵船大漂角仿真与自航模试验已有验证[5]。低速下以 $U^2$ 无因次化的体系病态，Yoshimura 等提出"海洋-港内统一操纵模型"扩展至靠离泊工况[7]。
- **浅水修正**：浅水使水动力导数显著增大且强非线性化，浅水 MMG 将导数表达为水深吃水比 $h/T$ 的函数[6]。量级感知：$h/T=1.2$ 时 KCS 的旋回纵距、战术直径可达深水的 2 倍以上[11]。
- **风、浪、流扰动**：风载普遍采用 Fujiwara 回归公式（风压系数按相对风向角奇偶谐波拟合）[8]；波浪在操纵时间尺度上只保留二阶平均漂移力作为慢变外力叠加，不规则波中旋回仿真与试验吻合良好[9]；定常流等效为对水相对速度替换。

标准验证船型方面，SIMMAN 系列研讨会确立了五个基准几何：KVLCC1/KVLCC2（VLCC 油船，前者航向不稳定环更大，用于检验模型对不稳定船的预报能力）、KCS（低 GM 集装箱船，横摇耦合显著）、DTMB 5415/5415M（双桨双舵水面战斗舰）、ONR Tumblehome（SIMMAN 2020 新增内倾舷侧船型）。这些船型公开了几何、试验数据与（部分）全套 MMG 参数，是任何新建 MMG 仿真内核的现成验收基准[1][10][11]。

### 2.4 验证基准 SIMMAN

SIMMAN 系列研讨会（2008 哥本哈根、2014 丹麦、2020 韩国）是操纵预报方法的行业盲测基准：各机构用各自方法对标准船型的旋回与 Z 形试验做盲预报，再与拖曳水池基准数据比对。第 30 届 ITTC 操纵性委员会对 KVLCC2 的统计给出了当前行业精度量级[11]：

| 指标 | SIMMAN 2020 | SIMMAN 2014 |
|---|---|---|
| Z 形试验平均预报误差 | **16%** | 27% |
| 旋回试验平均预报误差 | **7%** | 6% |
| 总体平均误差 | **11%** | 16% |

即十余年间 Z 形（强非线性、对导数与舵模型最敏感）误差下降约 40%，旋回误差稳定在 6–7% 量级；**MMG 类系统法的工程精度大致为"旋回 5–10%、Z 形 15–20%"**[11]。SIMMAN 2008 的定性结论至今仍成立：使用自建模试验数据的"自研"方法结果更好；试验大纲与数学模型必须一致、避免外推；低 GM 船必须计入横摇[10]。这些结论共同指向一点：**模型精度瓶颈不在方程形式而在参数获取质量**——这为第 4 章的精度优化方案调研定下了基调。

![](figures/fig08_accuracy_roadmap.png)
<p align="center">图3：SIMMAN 2014→2020 预报误差演进——Z 形误差由 27% 降至 16%，旋回误差稳定于 6–7%，行业整体精度持续提升但瞬态响应仍是短板[11]</p>

## 3. MMG 仿真可视化方案

### 3.1 技术全景

船舶操纵仿真的输出本质上是状态时间序列 $\boldsymbol{x}(t)=[u,v,r,\psi,x_0,y_0]^{\mathsf{T}}$（可扩展舵角、桨转速等），可视化技术围绕"如何把这些序列以及三维运动姿态呈现给人"展开。本次调研把技术全景归纳为四个层次：离线时域出图（论文/试验报告）、交互式分析面板（结果评审、调参监控）、三维视景仿真（操纵模拟器、对外演示）、Web 与数字孪生（在线分发、监控大屏），再叠加实时/人在环（HIL、操舵模拟器、VR/AR）这一正交维度。

![](figures/fig03_vis_taxonomy.png)
<p align="center">图4：船舶操纵仿真可视化技术分类全景——离线出图 / 交互面板 / 三维视景 / Web 数字孪生四类主线，HIL 与 VR/AR 为实时正交维度</p>

### 3.2 流水线架构

调研中最重要的架构性结论是：**"视景引擎只负责渲染，操纵数学模型（MMG/CFD 水动力）作为外部模块通过插件/API 注入"是业界标准做法**。HR Wallingford（全球船舶导航仿真头部机构）用 Unity Industry + HDRP 升级其船舶操纵训练模拟器时，就是把自研水动力/波浪数值模型整合进可视化引擎，训练方案交付时间"从数月缩短到数周"[18]；CM Labs Vortex Studio 2019c 打通了 Unreal 与 MARIN 高保真操纵/耐波模型的连接[19]。这一"仿真内核与可视化前端解耦"的流水线架构，与本项目"C99 仿真内核（`ar_sim`）+ 外部 Python 绘图/Web UI"的结构完全同构——意味着本项目在不改动内核的前提下，可以在任意可视化档位之间升级。

![](figures/fig04_vis_pipeline.png)
<p align="center">图5：MMG 仿真可视化流水线架构——水动力内核（MMG/CFD）经 CSV/流式接口输出状态序列，前端按档位接入离线出图、交互面板、游戏引擎视景或 Web 数字孪生</p>

流水线各环节的共性技术要点包括：仿真积分步长（典型 0.01–0.1 s）与渲染帧率（≥30 fps，VR 需 ≥90 fps）解耦，常用插值外推平滑运动；数据接口以"状态量 + 指令/实际执行器 + 辨识估计 + 调参遥测"分层列设计为公约数；浏览器端姿态插值用四元数 SLERP，实时链路用 WebSocket/MQTT 推送状态帧。

### 3.3 时域数据可视化

时域数据可视化是最基础、使用最频繁的一档，典型图表类型包括：

| 图表类型 | 绘制内容 | 典型用途 |
|---|---|---|
| 时序曲线 | $u(t),v(t),r(t),\psi(t),\delta(t),n(t)$ 多子图叠绘 | Z 形/旋回试验过程分析、参数辨识残差诊断 |
| 航迹图（俯视图） | $(x_0,y_0)$ 平面轨迹 + 船型轮廓沿航向摆放 | 旋回圈直径/进距/战术直径量取，IMO 标准对比 |
| 极坐标旋回图 | 不同舵角下旋回直径、定常回转率的参数曲线族 | 回转性随舵角/吃水/航速的全局规律展示 |
| 相图 | $(v,r)$ 或 $(\psi,r)$ 相轨迹 | 航向稳定性判别、非线性动力学分析 |
| 3D 轨迹/姿态图 | 三维轨迹加横摇 $\phi$、纵摇 $\theta$ | 波浪中操纵（6DOF 耦合）结果展示 |

IMO MSC.137(76) 标准要求提交标注进距 $A_d$、战术直径 $D_T$、定常旋回直径 $D_s$ 的航迹图作为操纵性预报依据[12]。主流技术栈的对比结论为：离线报告/论文场景 MATLAB 或 Matplotlib 足够（脚本级成本、出版级矢量图）；交互分析与结果评审首选 Plotly/Dash（交互缩放/悬停/联动，百行级 Python 即可搭监控面板，10⁵ 点以上需 WebGL 的 scattergl 模式）；实时流式监视首选 Bokeh Server 或 PyQtGraph（后者微秒级刷新，是纯桌面实时曲线性能最好的方案，适合配合 C 内核 socket 输出做在线监视）。

MMG 的模块化结构对可视化提出了一个独特要求（也提供了独特机会）：**按模块提供分量级曲线对比**。即除了总量 $\psi(t),\delta(t)$ 外，还应能分解绘制 $X_H/X_P/X_R$ 受力贡献、按 $(\beta,r')$ 绘制水动力曲面、按 $J$–$K_T$ 绘制桨工况点——这是参数辨识误差定位的关键手段[15]。

### 3.4 三维视景与模拟器

船舶操纵视景仿真经历了三代技术路线。第一代是专用实时渲染引擎（MultiGen Creator + Vega Prime、OpenSceneGraph）：上海海事大学综合船舶操纵模拟器即以 Vega Prime 做场景管理，驱动 12 通道 360° 环幕投影，支持昼夜/能见度/海浪/尾迹效果[23]；优点是工程成熟、支持多通道与传感器视景，缺点是软件陈旧、授权昂贵、开发门槛高，新项目较少选用。第二代是游戏引擎（Unity HDRP、Unreal Engine 5），已成为当前主流：HR Wallingford 的 Unity 案例将交付周期从数月压缩到数周，Harwich Haven 港引航员每年至少 2 天在其模拟器上复训[18]；Wärtsilä 2026 年发布的 NTPRO 7 航海模拟器采用 Unreal Engine 5。优点是画质与沉浸感最强、VR 即插即用、资产生态大；缺点是商业授权费用与 C/Fortran 水动力内核的中间层开发成本。第三代是 Web 引擎（Three.js、CesiumJS、Babylon.js），浏览器零安装分发，与数字孪生融合（见 3.5 节）。此外，Kongsberg K-Sim、Wärtsilä NTPRO、VSTEP NAUTIS 等商业全任务模拟器开箱即用且认证齐全（STCW/DNV），但百万级采购成本与黑盒模型使其适合培训采购而不适合科研。学术与开源侧，NTNU 的 MSS（Marine Systems Simulator）MATLAB/Simulink 工具箱代表学术工具链一端[26]，Python 开源 MMG 实现 shipmmg[27] 与 pymaneuvering[28] 代表开源 MMG 生态一端，均可作为自建仿真内核的交叉验证基准（见 5.2 节）。

视景系统的共性技术要点：地形用 DEM + 卫星影像建模；海面用 Gerstner 波或 FFT（JONSWAP/PM 谱）叠加，船行波与尾迹单独建模；多通道投影需几何校正、边缘融合与帧同步。

### 3.5 Web 与数字孪生

Web 路线是近年增长最快的方向。官方机构实践已验证了成熟组合：日本 NMRI（国立海事技术研究所）的 Ship Design JS 门户全部用 JavaScript + **Three.js（3D 姿态）+ Plotly.js（时序曲线）** 实现船舶设计/水动力分析 Web 应用[20]——证明"Three.js 管 3D、Plotly 管时序"是业界已验证的范式。Cesium 则定位数字孪生 3D 地理空间底座，适合"船在真实地球坐标系中航行"的 AIS 航迹回放与港口级监控场景。

数字孪生侧，Kongsberg Digital 以 Vessel Insight 数据平台驱动的海事数字孪生已落地，首个功能即纵倾优化建议、船舶 3D 可视化与船周态势感知，Höegh Autoliners 为首家试点客户[21]；数字孪生的定义要点是"物理对象在数字空间的表达，靠实时数据流保持同步"，典型应用为性能监控与航速优化、预测性维护、纵倾/能效优化与训练仿真[22]。对本项目而言，Web 路线（Three.js + Plotly.js + WebSocket）是把"C 仿真内核 + Python 调参链"升级为"可分享的在线演示/监控"的最低成本路径——无需商业授权，且可直接复用现有 CSV/流式输出。

### 3.6 实时与人在环

硬件在环（HIL）把真实控制器（自动舵/操舵仪）接入实时仿真机，仿真机运行船舶动力学模型并回传传感器信号，在实船试验前验证控制器鲁棒性。DNV 提供面向海事控制系统的 HIL 测试服务，覆盖操舵系统等关键设备的错误与鲁棒性检验[24]。HIL 要求模型在实时目标机上以固定步长运行，满足"每步计算耗时 < $\Delta t$（典型 1–10 ms）"。本项目的 C 语言仿真内核单拍耗时微秒级（`--validate` 内置判据要求单拍 < 5000 μs，实测余量 4 倍以上），天然满足该约束，具备直接升级为 HIL 被控对象模型的条件。

人在环（HITL）即操舵/船桥模拟器：真人操舵 → 操纵模型解算 → 视景/仪表反馈，标准体系为 STCW 公约 + DNV 模拟器认证。训练价值已被反复量化——模拟器使"极限工况下无风险训练"成为可能[18]。VR/AR 方向，VR 船桥方案突破了实体模拟器昂贵、场地受限的瓶颈，但需评估副作用：对照研究显示 VR 船桥模拟器存在模拟器眩晕（simulator sickness）风险，症状与触发因素已被系统量化，机构引入 VR 培训需针对性设计缓解措施[25]。

### 3.7 本项目可视化实践

本项目已在 Nomoto 基线上建成一条完整的可视化链路：`ar_sim` 七形态场景（阶跃矩阵、全验证、RLS 辨识、自动 Z 形试验、ESC 长期、全链路调参、六机动）以 50 Hz 输出统一格式 CSV（11 列通用场景 / 35 列调参收敛），由 `plot_sim.py`（五子图静态出图 + 极坐标机动轨迹 + 多文件平铺 + 指标表）、`plot_convergence.py`（收敛三图）、`animate_sim.py`（GIF/MP4 动画）三件套离线出图，另有 `esc_monitor.py` 六联图实时监测与单文件 Web 调试 UI（三路 Canvas 实时曲线 + WebSocket 对接真实 ECU）。`sim_results/` 现沉淀 14 个 CSV、22 张 PNG、13 个 GIF 的"场景-结果"图库。以下三张代表性产物说明其物理含义：

![](figures/fig09_case_zigzag.png)
<p align="center">图6：本项目 Z 形机动仿真结果（maneuver_zigzag.png）——±10° 舵 / 航向越过 ±15° 换舷的标准 Z 形序列，航向呈 3 个完整摆荡（峰值约 ±22°），绿色竖线处序列结束切回航向保持模式，增益由试验初值跳变为调度表值后航向收敛回 0°；舵角平台 ±10° 与 ±35° 限幅虚线对比清晰。该图对应 MMG 仿真中最典型的 IMO Z 形操纵性试验工况</p>

![](figures/fig10_case_turning.png)
<p align="center">图7：本项目旋回机动极坐标图（maneuver_circles_polar.png）——15° 恒舵角 360° 定常回转，极坐标 θ=航向、r=累计转首角，轨迹从圆心螺旋展开约两圈至外圈（累计转首约 740°，含进入段超调），直观展示定常回转的角动量累积过程；对应 MMG 仿真中的旋回试验（turning circle test）工况，旋回直径与定常回转率是 IMO 衡准核心指标</p>

![](figures/fig11_case_rls.png)
<p align="center">图8：本项目 RLS 在线辨识收敛曲线（tune_rls.png）——1200 s 全链路调参试验中，K̂ 从 0 出发约 400 s 收敛到真值 0.2（红虚线），T̂ 经初期负值毛刺后单调爬升至真值 8 s，绿竖线标注基线建立时刻；证明本项目辨识数据链已闭环跑通，为升级 MMG 导数辨识提供了现成脚手架</p>

对这三张图的综合解读：图 6、图 7 对应的是 IMO MSC.137(76) 标准操纵性试验（Z 形与旋回）在 Nomoto 级模型上的数值复现，其场景序列框架（Leg 状态机 + 三类触发）可直接承载 MMG 内核下的 10°/10°、20°/20° Z 形与 35° 旋回试验；图 8 对应的是辨识链路的收敛性证据——本项目辨识器已具备激励门（|δ|>3° 且 |r|>0.5°/s）、物理合理性门限（K∈(0,2]、T∈[1,60]）、激励周期自适应（Z 形翻转周期 ≥ max(4T, 4/(ζωₙ))）等防有偏辨识的工程机制。这些资产在 MMG 升级中全部可复用：只需把 `nomoto_plant.h` 替换为 MMG 三自由度模块，其余场景、判据、CSV 格式、绘图与 Web 链路保持不变。

## 4. 模型精度优化方案

### 4.1 精度误差来源

MMG 仿真精度的误差来源可归纳为四类。**其一，水动力导数误差**：模型精度瓶颈不在方程形式而在参数——水动力导数与船-桨-舵干涉系数需由拘束模试验、CFD 或系统辨识确定，SIMMAN 统计表明参数来源一致性比模型形式更影响预报精度[10][11]。**其二，尺度效应**：Froude 相似无法同时满足 Reynolds 相似，模型尺度粘性流场与实船存在系统性差异——模型尺度舵处伴流更大使舵效降低、模型桨负荷更高又部分抵消，斜航分离阻力依赖 Re 数；URANS 对比 KVLCC2 模型尺度（$Re\approx5\times10^6$）与实船尺度（$Re\approx5\times10^9$）证实尺度效应对导数有可观影响，船-桨-舵相互作用力同样是显著来源[49][50]。**其三，环境扰动**：风、浪、流等外部力若未建模或建模粗糙，直接以"等效外力误差"进入仿真；本项目当前的风浪扰动即是以等效扰动舵角叠加进 Nomoto 输入的简化处理。**其四，模型结构失配**：3-DOF 模型用于低 GM 船缺横摇耦合、标准多项式用于大漂角/低速工况截断误差增大、港内工况滑流失效等，属方程形式本身的不适定，需靠结构扩展解决[4][51]。四类来源对应后文四类优化路线：参数辨识类（精化参数）、数据获取类（改善参数来源）、模型结构改进类（消除结构失配）、验证与不确定性量化（评估并约束残差）。

### 4.2 参数辨识类

参数辨识（系统辨识，SI）直接从自航模自由操纵试验或实船试航的运动时间序列反推模型参数，成本低、无尺度效应，是"模型精度优化"中最贴近实船的途径。辨识的数学提法分两类：**方程误差法**把运动方程改写为关于参数 $\boldsymbol\theta$ 的线性回归 $\mathbf{y}=A(\mathbf{x})\boldsymbol\theta+\boldsymbol\varepsilon$，LS 及其变体、LS-SVM 参数化辨识属此类；**输出误差法**以仿真输出与实测轨迹偏差最小化为目标，无解析梯度时用 GA/PSO/CMA-ES 等全局优化，Kalman 滤波系则把参数增广进状态向量在线递推[15][29]。

![](figures/fig05_ident_flow.png)
<p align="center">图9：MMG 参数辨识通用流程——试验/CFD/实船数据经预处理（无因次化、去噪）后进入两类辨识路径（方程误差回归 / 输出误差优化或滤波），辨识结果经交叉验证与不确定度评估后回注模型</p>

下面分四个小类逐一展开。

**(1) 经典最小二乘系（LS / CLS / RLS）**。批量最小二乘是起点：Abkowitz 1980 年系统建立了从操纵试验辨识水动力特性的方法[3]。干净仿真数据上线性导数可恢复到与真值几乎一致，但有噪声/共线性时 OLS 解不稳定，参数会出现量级很大但相互抵消的虚假值（cancellation 效应）；KCS 自航模试验对比显示四者精度排序为 UKF > EKF > KF > OLS[31]。针对病态问题，主流做法是加约束或罚项：岭回归（Tikhonov $\ell_2$ 罚）在"先估计后建模"（EBM）框架下从实船试航数据辨识系数并抑制参数漂移[30]；基于 KCS 的 URANS 自由操纵数据系统比较 OLS/Lasso/Ridge/SVR 的结论是 **Ridge 在计算效率与预测精度间折中最好，用辨识模型重构训练工况时 IMO 操纵指标的平均相对误差约 0–2.4%**[29]；截断 SVD 的"最优截断 LS-SVM"对病态核矩阵丢弃小奇异值方向，并给出参数置信界[36]。递推最小二乘（RLS）带遗忘因子 $\lambda\in(0,1]$（常取 0.95–0.999）可在线跟踪慢时变参数，国内奠基性教材为贾欣乐、杨盐生《船舶运动数学模型》[40]；近年多新息推广用实船试航数据辨识 4-DOF 模型，FFRLS-MPC 把带遗忘因子 RLS 与 MPC 耦合应对时变扰动[39]。局限：$\lambda$ 过小协方差爆胀、过大跟踪慢，同样受共线性影响，多用于低维响应模型或经简化的参数集——本项目现有 RLS 辨识链（Nomoto K/T + 激励门 + 物理门限）正是这一小类的工程实现。

**(2) 状态估计类（EKF / UKF / EnKF）**。核心思路是把待估参数并入状态向量做随机游走增广，对非线性状态空间模型递推滤波；EKF 需推导雅可比并局部线性化，UKF 用 $2n+1$ 个 sigma 点经无迹变换传播均值与协方差，免线性化误差。代表工作与定量结论：Hwang 1980 年首次用 EKF 从 ESSO OSAKA 实船试航辨识操纵系数[15]；Araki 等证明 EKF-SI 可取代大量约束模试验重建操纵系数，但定量一致依赖数据质量[33]；UKF 对模型不确定性比 EKF 更鲁棒，KCS 自航模在线辨识精度 UKF>EKF>KF>OLS，滚动小波去噪后收敛更快更稳[31]；MMG 低速靠泊模型的 UKF/EnKF 对比得出重要结论——**建模误差对估计精度的影响远大于观测噪声，UKF 对建模误差更稳健**[32]。局限：滤波法强依赖模型结构正确性，高维时 sigma 点与病态协方差成为负担。

**(3) 机器学习类（LS-SVM / NN / PINN）**。LS-SVM 取线性核时回归系数即水动力导数，天然适合参数化辨识：Luo & Zou 2009 年首次用 LS-SVM 辨识 Abkowitz 模型系数，成为该方向被引最多的经典[34]；LS-SVM+小波阈值去噪在 KVLCC2 上实现**线性导数大多非常接近真值、高阶导数误差较大但 20°/10° 与 15°/15° Z 形及 35° 旋回预测仍与参考吻合**——大舵角下高阶导数误差会累积放大[35]。神经网络系（RNN/LSTM）在训练工况内轨迹误差可压到百分之几，但属黑箱、外推差、易过拟合。物理信息神经网络（PINN）把 MMG 方程残差作为软约束嵌入损失函数 $\mathcal L=\mathcal L_{\rm data}+\lambda\mathcal L_{\rm physics}$，小样本下即可同时辨识物理参数，首次应用于 USV 动力学辨识时仅用若干 Z 形工况数据即验证有效[37]；局限是训练成本高、损失权重需调、参数置信度量化不成熟。

**(4) 智能优化类（GA / PSO / CMA-ES）**。输出误差框架下直接最小化轨迹失配，无需回归结构、可处理不可微目标、参数可加箱型约束。标志性结果是 CMA-ES 探索 57 个 MMG 参数：**以随机操纵为主的训练集辨识出的模型对自由操纵试验的吻合优于拘束模试验（CMT）取参方案，且仅需约 1 小时船模试验数据（实船折算约 7 小时）**[38]；实船尺度上，CMA-ES 以实船旋回数据微调 MMG 的 12 个参数（含 $t_R,a_H,x_H',\varepsilon,\kappa,\gamma_R$），把搜索范围约束在既有参数值邻域内保证物理合理性，所有算例仿真精度均获改善，但探索半径过大（$a_r=0.6$）出现过拟合[13]。局限：同时估计多参数时出现抵消效应，参数单独物理意义丧失；计算量大（该例 10 万代/5 天工作站）。

![](figures/fig06_methods_compare.png)
<p align="center">图10：参数辨识方法横向对比——精度、在线能力、数据需求、计算成本、可解释性五维画像（LS 系 / Kalman 系 / SVM 系 / NN-PINN 系 / 全局优化系）</p>

四个小类的横向对比可概括为：精度上全局优化与 UKF 系最高，工程实用性上 Ridge/RLS 最平衡，在线能力上 RLS/UKF 独有，可解释性上 LS 系与 LS-SVM（线性核）最优、纯 NN 最差。文献证据一致表明：**先做共线性诊断（VIF）与参数集缩减，再选辨识器，比更换算法收益更大**[29][41]；训练数据优先"大角度 Z 形 + 旋回 + PRBS/随机操纵"组合，时长折算实船数小时即可支撑灰箱辨识[38][42]；辨识结果必须报告不确定度（LS 协方差、MCMC 后验或重复辨识散布）[54]。

### 4.3 数据获取类

参数获取的传统四条途径为拘束模试验、自航模试验、实船试航/营运数据、CFD 虚拟拘束试验，四者在成本、周期、精度上差异显著：

| 途径 | 单次成本 | 典型周期 | 数据精度/性质 | 主要风险 |
|---|---|---|---|---|
| 拘束模试验（PMM/旋臂） | 高（水池档期+船模制造） | 数月（含排期） | 高，可解耦全部导数 | 尺度效应；设备/滤波引入不确定性[47] |
| 自航模试验 | 中 | 数周 | 中；直接得操纵指标，导数需辨识 | 尺度效应；共线性；激励设计敏感[48] |
| 实船试航/营运数据 | 试航高、营运数据低 | 试航数天；营运长期积累 | 试航权威但工况少；营运数据噪声大、激励不充分 | 环境不可控 |
| CFD 虚拟拘束试验 | 低~中（算力） | 数天~数周 | 线性导数误差 <10%、非线性 <20%[46] | 湍流模型/网格敏感；导数需按目标 Fr 提取[44] |

PMM 自 Chislett & Strøm-Tejsen 以来是评估操纵性"最流行的方法"，运动变量完全可控、可逐类解耦导数，是 SIMMAN 指定的基准数据来源；但水池昂贵排期长，且只能做模型尺度。自航模直接给出战术直径、超越角等操纵指标，可与 IMO 衡准直接比对，但导数间多重共线性需专门处理。实船试航零尺度效应、结果权威，但工况有限、环境不可控；营运数据（AIS/船载监测）成本低、量大，适合数据驱动建模与在线辨识，但多为满载小舵角工况、激励不充分。CFD 虚拟拘束试验用 RANS/URANS 数值复现 PMM 工况再提取导数，是近年性价比最高的途径：OpenFOAM 对 KCS 裸船体的虚拟 PMM 试验在 Fr=0.201 时**旋回直径与模型试验相差 <4%**，且发现导数必须在目标航速对应 Fr 下提取，否则误差显著增大[44]——试验与数值研究同样表明 $X_{vv},Y_v,N_v$ 等导数随航速变化明显，低速工况必须单独获取导数[52]；对 DTMB5415 的数值 PMM 研究表明线性导数误差 <10%、非线性 <20%，结合 4-DOF MMG 的旋回/Z 形仿真与自航试验吻合，"满足工程精度同时大大减少计算成本"[45][46]。计算成本量级上，系统级（MMG）150 s 仿真在普通 i7 上约 50 s 完成，同船型 CFD 直接模拟 19 s 物理时间需 Xeon E5 约 225 h——**"CFD 离线产导数、MMG 在线快仿真"是当前主流分工**。尺度效应修正方面，舵效修正（REC/RSC）通过在自航模上加辅助推进器使模型舵法向力与实船相似来改善相似性[49]；以模型尺度导数为骨架、用实船试航数据微调参数的数据驱动路线，本质上是把尺度效应吸收进参数修正量[13]。

### 4.4 模型结构改进类

结构改进针对的是"方程形式本身不适定"的误差。三个方向已在 2.3 节作为 MMG 扩展介绍（4-DOF 横摇耦合、大漂角/低速、浅水/环境扰动），此处不再重复公式，只强调精度收益量级：低 GM 集装箱船计入横摇后，旋回横倾与帆诱导阻力预报误差可从"相差一倍"压到与试验吻合[4][16]；浅水 $h/T=1.2$ 工况不计浅水修正时旋回指标误差可达一倍以上[11]；低速/靠泊工况标准 MMG 失效，需统一操纵模型或 RNN 辨识的低速模块[7][51]。**经验公式粗估非线性导数 + 重点精算线性导数**的快速预报方案也有依据：敏感度分析发现线性导数对操纵运动影响大、非线性导数影响小[45]。

更前沿的方向是**灰箱混合建模**：保留 MMG 物理骨架，用数据驱动手段修正参数或残差，兼顾可解释性与非线性表达力，数据需求低于纯黑箱。代表路线包括：加速度级残差补偿（RM-SVM/RM-RF）；参数级辨识（4-DOF MMG + LS-SVM 灰箱）；**力/力矩级补偿 + 输出约束**——MMG 与前馈神经网络在力/力矩层面集成，以 MMG 已知结构性残差量级（20%）作为 NN 输出限幅、配 kNN 距离 OOD 检测抑制训练分布外输出，**预测精度较纯 MMG 平均提升约 30–50%，且仅 2330/4338 个样本即完成训练**[14]；高斯过程残差（MMG-GP）；轨迹级 LSTM 误差修正（30 s 预报平均位置误差降低 4 m 乃至 90%，但结构黑箱化）；物理信息神经网络（Nomoto 参数化主干 + LSTM 残差）。关键设计经验有三：补偿位置选力/力矩级优于轨迹级（保持 MMG 结构完整、可做力分解与因果分析）；给数据驱动分量加物理界，让 NN 只补偿结构性误差而非拟合噪声；随机操纵数据比标准旋回/Z 形更能覆盖状态空间，多步损失使观测噪声贡献以 $1/T$ 衰减[14]。此外，稀疏辨识（SINDy）从候选函数库中稀疏回归出显式动力学方程[53]，可用于**发现 MMG 缺失的非线性项结构**再回馈到模型改进。

![](figures/fig07_hybrid_model.png)
<p align="center">图11：灰箱混合建模架构——MMG 物理骨架 + 力/力矩级 NN 残差补偿 + 输出约束与 OOD 检测，精度较纯 MMG 提升约 30–50%[14]</p>

### 4.5 验证与不确定性量化

精度优化的闭环离不开规范的验证与不确定性量化（V&V / UQ）。行业基准层面，SIMMAN 研讨会以盲测比对确立标准船型（KVLCC2/KCS/ONRT）与评估指标——SIMMAN 2014 起同时统计提交结果的散布（标准差）与相对基准数据的 % 误差，以绝对值误差均值评估预报能力；ITTC 推荐规程 7.5-02-06-06 规定了验证用基准数据[11][12]。不确定度传播层面，ITTC 规程 7.5-02-06-04 给出完整链条：把不确定度源分解为模型特性、PMM 几何/控制、测量精度、水池环境、数据采集、后处理六大类，灵敏度系数解析求导，再用 Monte Carlo 按"力测量 PDF → 导数 PDF → 操纵指标 PDF"传播，得到战术直径、超越角等关键指标的概率分布[47]。敏感性分析层面，把水动力导数在均值 ±10%～±60% 范围摄动计算敏感度指数，可识别对操纵预报最关键的导数——敏感性排序直接决定"哪些导数值得花 PMM/CFD 成本精测、哪些可用经验公式"[45]。模型选择层面，交叉验证框架（逆动力学回归 + EKF + RTS 平滑降噪，训练/验证工况分离，用 Z 形训练、旋回验证避免自洽假象）已被证明只用 Z 形试验数据训练即可准确预报旋回圈[43]。辨识结果的不确定度可由 LS 协方差近似（$\mathrm{cov}(\hat{\boldsymbol\theta})\approx\hat\sigma^2(A^{\top}A)^{-1}$）、截断 LS-SVM 置信界或 MCMC 后验分布给出[54]。

## 5. 方案对比与选型建议

### 5.1 方案大汇总表

把第 3、4 章调研的全部方案按"可视化方案"与"精度优化方案"两大族汇总如下（评分：低/中/高；成本周期为相对量级）：

| 方案种类 | 代表方法/工具 | 精度收益 | 成本周期 | 实时性 | 适用阶段 |
|---|---|---|---|---|---|
| 可视化·离线时域出图 | MATLAB / Matplotlib | —（呈现层） | 极低，脚本级 | 离线 | 论文/试验报告、辨识出图 |
| 可视化·交互分析面板 | Plotly/Dash、Bokeh | — | 低，百行级 Python | 秒级刷新 | 结果评审、调参监控 |
| 可视化·三维视景 | Unity/Unreal；Vega Prime/OSG | — | 中~高（数周~数月+授权） | ≥60 fps | 培训模拟器、对外演示、VR |
| 可视化·Web 数字孪生 | Three.js + Plotly.js + WebSocket | — | 中低 | WebSocket 流 | 在线演示、监控大屏 |
| 可视化·实时/人在环 | Speedgoat/dSPACE HIL；VR 船桥 | — | 高（设备+集成） | 硬实时 1–10 ms | 控制器装船前验证、培训 |
| 精度·参数辨识（LS 系） | OLS/Ridge/TSVD/Lasso、RLS+遗忘因子 | 训练工况 IMO 指标 MRAE≈0–2.4%（Ridge）[29] | 低，小时级 | 可在线（RLS） | 算法开发、在线自适应 |
| 精度·参数辨识（Kalman 系） | EKF/UKF/EnKF 增广 | UKF>EKF>KF>OLS；可替代部分拘束试验[31][33] | 中 | 可在线 | 试航/自航模数据反演 |
| 精度·参数辨识（机器学习系） | LS-SVM/截断 LS-SVM、PINN | 线性导数误差百分之几[35]；PINN 小样本有效[37] | 中 | 离线为主 | 仿真/PMM 数据辨识 |
| 精度·参数辨识（全局优化系） | GA/PSO/CMA-ES | 全工况优于 CMT 取参，约 1 h 船模数据[38] | 高（天级计算） | 离线 | 离线精调、实船参数微调 |
| 精度·数据获取 | PMM/旋臂、自航模、实船试航、CFD 虚拟 PMM | CFD 线性导数 <10%、旋回直径 <4%[44][46] | 数月（试验）/ 数天~数周（CFD） | 离线 | 设计阶段取参 |
| 精度·结构改进 | 4-DOF 横摇、浅水/大漂角/低速扩展、灰箱混合 | 灰箱较纯 MMG 提升约 30–50%[14] | 中~高 | 灰箱可近实时 | 精度攻坚、数字孪生 |
| 精度·验证与 UQ | SIMMAN 盲测、ITTC 7.5-02-06-04 Monte Carlo、交叉验证 | 量化残差、约束置信度 | 低~中 | 离线 | 验收与交付 |

### 5.2 面向本项目的三阶段路线建议

本项目的现实定位是"Nomoto (K,T) 基线 + 完整可视化/辨识工具链"，MMG 为明确的升级方向（docs/ship_energy_research 中已作为 MPC 目标方案出现）。据此给出三阶段路线：

**近期（内核替换，复用现有链路）**：按第 2 章公式在 `control/sim/` 下实现 3-DOF MMG 模块（三方程 + 船体三阶多项式 + $J$–$K_T$ 桨模型 + 舵力 $t_R/a_H/x_H$ 结构），替换 `nomoto_plant.h` 被控对象；七形态场景、CSV 接口、plot_sim/plot_convergence/animate 可视化链与 Web UI 全部复用，只需在状态列增补 $u,v$ 与桨舵分量。验收基准用 KVLCC2（Yasukawa–Yoshimura 2015 公开全套参数[1]）复现 35° 旋回与 10°/10°、20°/20° Z 形，以 SIMMAN 统计误差量级（旋回约 7%、Z 形约 16%[11]）作为内核验收参照，并与开源实现 shipmmg（Python，JASNAOE 标准）[27]、pymaneuvering（MMG+Abkowitz 深浅水）[28] 交叉验证。可视化侧沿用 Matplotlib 离线链，按需把 CSV 喂给 Dash 面板升级交互评审，无需改动 C 内核。

**中期（参数体系建设，CFD/经验公式取参 + 在线辨识）**：参数来源按"经验公式粗估 + 重点导数精算"策略组织——敏感度分析支持"线性导数精算、非线性导数粗估"[45]；有条件时用 CFD 虚拟 PMM 取参（线性导数误差 <10%、旋回直径 <4%，成本远低于水池试验[44][46]），且导数按目标 Fr/航速提取[44]。在线辨识沿用并扩展现有 RLS 链：响应模型层继续用 RLS+遗忘因子（本项目激励门、物理门限、节拍自降频等机制与文献主流一致[39][40]），水动力导数层引入批量 Ridge/截断 LS-SVM 或 UKF 增广估计[29][31][36]；激励设计移植本项目已固化的量化经验（Z 形翻转周期 ≥ max(4T, 4/(ζωₙ))、激励门 |δ|>3°）并升级为"大角度 Z 形 + 旋回 + PRBS/随机操纵"组合[38][42]。辨识交付必须附 VIF 共线性诊断与不确定度报告[41][54]。

**远期（灰箱混合 + 数字孪生可视化）**：模型侧走"MMG 骨架 + 力/力矩级 NN 残差 + 20% 输出约束 + OOD 检测"的灰箱路线（精度提升约 30–50%，千级样本即可训练[14]），把尺度效应与结构失配吸收进数据驱动修正项，并可探索 SINDy 发现缺失非线性项[53]。可视化侧沿"Three.js（3D 姿态）+ Plotly.js（时序）+ WebSocket"的 Web 路线升级为可分享的在线演示/监控——这是业界官方机构验证过的组合[20]，也是本项目"C 内核 + 外部 UI"架构的自然延伸，无需商业授权；若进一步面向培训或验收演示，再评估 Unity/Unreal 视景（水动力内核外置注入模式[18][19]）与 HIL 实时目标机部署（C 内核单拍微秒级，天然满足 1–10 ms 硬实时约束[24]）。

## 6. 结论与调研方案种类总结

本报告围绕"MMG 模型体系—仿真可视化—模型精度优化"三条主线完成调研。核心结论：MMG 模块化模型是操纵仿真的事实标准，其工程精度量级为旋回 5–10%、Z 形 15–20%，精度瓶颈在参数而非方程形式[10][11]；可视化领域"视景引擎与外部水动力模型解耦"是业界标准架构，与本项目"C 内核 + 外部可视化"同构[18][19]；精度优化应优先建设"参数标定-微调"工具链，灰箱混合是当前最稳妥的精度攻坚路线[13][14]。本项目作为 Nomoto 阶段的完整工程基线，其场景框架、CSV 接口、可视化链与辨识数据链在 MMG 升级中全部可直接复用。

将本次调研覆盖的全部方案归纳成体系化类别清单如下（每类一句话定位）：

**可视化方案 4 类**：

1. **离线时域出图**（MATLAB/Matplotlib/Gnuplot）：脚本级成本的静态图表生产，面向论文、试验报告与 CI 自动化，是任何仿真平台的必备底座。
2. **交互式分析面板**（Plotly/Dash、Bokeh、PyQtGraph）：以低成本换取缩放/联动/实时刷新的分析交互，面向结果评审、调参监控与在线监视。
3. **三维视景与全任务模拟器**（Vega Prime/OSG、Unity/Unreal、商业模拟器 K-Sim/NTPRO/NAUTIS）：以渲染沉浸感服务培训与演示，水动力内核作为外部模块注入，认证齐全的商业产品适合采购不适合科研。
4. **Web 与数字孪生**（Three.js/Cesium + Plotly.js + WebSocket、Kongsberg 式数字孪生平台）：浏览器零安装分发 + 实时数据流同步的在线表达，是仿真成果对外分享与运营监控的最低成本路径。
（实时/人在环 HIL 与 VR/AR 作为正交维度贯穿 3、4 两类。）

**精度优化方案 5 类**：

1. **参数辨识类·经典最小二乘系**（OLS/Ridge/TSVD/Lasso、RLS+遗忘因子/多新息）：方程误差框架下的回归求解，工程实用性最平衡，RLS 系是在线自适应的主力。
2. **参数辨识类·状态估计系**（EKF/UKF/EnKF 参数增广）：把参数并入状态在线递推，精度优于 LS 系且 UKF 免雅可比，但强依赖模型结构正确性。
3. **参数辨识类·机器学习与全局优化系**（LS-SVM/NN/PINN、GA/PSO/CMA-ES）：前者以核方法或物理约束网络处理非线性与小样本，后者以轨迹级输出误差全局寻优达最高精度，代价是计算量与参数可解释性损失。
4. **数据获取类**（拘束模试验 PMM/旋臂、自航模、实船试航/营运数据、CFD 虚拟 PMM）：决定参数来源质量的上游环节，CFD 虚拟试验以"线性导数误差 <10%、成本数天~数周"成为性价比最高的取参途径。
5. **模型结构改进与验证类**（4-DOF/浅水/大漂角/低速 MMG 扩展、灰箱混合建模、SINDy 方程发现；SIMMAN 盲测、ITTC UQ 规程、交叉验证）：前一组消除方程形式失配、以灰箱混合取得 30–50% 精度提升，后一组以规范化 V&V/UQ 闭环量化并约束残差，二者共同构成精度攻坚的收尾环节。

## 7. 参考来源

[1] Yasukawa H, Yoshimura Y. Introduction of MMG standard method for ship maneuvering predictions. J. Mar. Sci. Technol. 20(1):37–52, 2015.
[2] Ogawa A, Koyama T, Kijima K. MMG Report-I, on the mathematical model of ship manoeuvring. Bull. Soc. Naval Archit. Jpn. 575:22–28, 1977（报告 II–IV 同卷）.
[3] Abkowitz M A. Measurement of hydrodynamic characteristics from ship maneuvering trials by system identification. SNAME Trans. 88:283–318, 1980.
[4] Yasukawa H, Sakuno R, Yoshimura Y. Practical maneuvering simulation method of ships considering the roll-coupling effect. J. Mar. Sci. Technol. 24(4):1280–1296, 2019.
[5] Okuda R, Yasukawa H, Yamashita T, Matsuda A. Maneuvering simulations at large drift angles of a ship with a flapped rudder. Appl. Ocean Res. 135:103567, 2023.
[6] Yoshimura Y. Mathematical model for the manoeuvring ship motion in shallow water. J. Kansai Soc. Nav. Archit. Jpn. 200:41–51, 1984；第 2 报（低速）210:77–84, 1988.
[7] Yoshimura Y, Nakao I, Ishibashi A. Unified Mathematical Model for Ocean and Harbour Manoeuvring. MARSIM 2009.
[8] Fujiwara T, Ueno M, Nimura T. Estimation of wind forces and moments acting on ships. J. Soc. Naval Archit. Jpn. 183:77–90, 1998.
[9] Yasukawa H. Simulation of ship maneuvering in waves (1st Report: Turning motion). JASNAOE 4:127–136, 2006.
[10] Stern F, Agdrup K, Kim S Y, et al. Experience from SIMMAN 2008—The First Workshop on Verification and Validation of Ship Manoeuvering Simulation Methods. J. Ship Res. 55(2):135–147, 2011.
[11] 第 30 届 ITTC 操纵性委员会报告（SIMMAN 2020 综述与 2020/2014 误差对比）, 2024. https://ittc2024.org/wp-content/uploads/2024/08/Report-of-the-Manoeuvring-Committee.pdf
[12] ITTC Recommended Procedure 7.5-02-06-06. Benchmark Data for Validation of Manoeuvring Predictions.
[13] Suyama R, Matsushita R, Wakita K, Maki A. Parameter fine-tuning method for MMG model using real-scale ship data. arXiv:2312.04224, 2023.
[14] Hatayama K, et al. Proposing a hybrid ship maneuvering model through force/moment-level integration of MMG and FNN with output constraints. J. Mar. Sci. Technol., 2026.
[15] Xu H, Hinostroza M A, Guedes Soares C. Review of System Identification for Manoeuvring Modelling of Marine Surface Ships. J. Mar. Sci. Appl., 2025.
[16] Sawada R, et al. Perspective on the Marine Simulator for Autonomous Vessel Development. arXiv:2407.19673, 2024.
[17] 沈灿良, 刘康. MMG分离建模在船舶操纵性能提升中的作用分析. 舰船科学技术 47(11), 2025.
[18] Unity 官方案例：HR Wallingford 船舶操纵训练模拟器（Unity Industry + HDRP）. https://unity.com/resources/hr-wallingford
[19] CM Labs. Vortex Studio 2019c（Unreal 与 MARIN 高保真操纵/耐波模型打通）. https://revolutioninsimulation.org/news_items/cm-labs-releases-vortex-studio-update-2019c-2/
[20] 日本国立海事技术研究所 NMRI. Ship Design JS 门户（Three.js + Plotly.js）. https://www.nmri.go.jp/study/research_organization/fluid/apps/ship-design-js/
[21] The Maritime Executive. Kongsberg Digital launching digital twin for maritime industry, 2022. https://maritime-executive.com/corporate/kongsberg-digital-launching-digital-twin-for-maritime-industry
[22] Baylon A M, Santos R M. Digital Twin Technology in Maritime. TransNav 19(4), 2025.
[23] 内河船舶操纵模拟器视景系统的建模与仿真（上海海事大学 12 通道 360° 环幕，Vega Prime 平台）.
[24] DNV. HIL Testing for Marine Systems（覆盖操舵等控制系统的硬件在环测试）. https://www.dnv.us/services/hil-testing-for-marine-systems-82952/
[25] Simulator Sickness in Maritime Training (VR vs full-mission bridge simulator). Appl. Sci. 15(16):9123, 2025.
[26] Fossen T I, et al. Marine Systems Simulator (MSS), NTNU. https://www.fossen.biz/MSS/
[27] ShipMMG. shipmmg: MMG 标准模型 Python 实现（JASNAOE 体系）. https://github.com/ShipMMG/shipmmg
[28] nikpau. pymaneuvering: MMG + Abkowitz 深水/浅水操纵仿真. https://github.com/nikpau/pymaneuvering
[29] Suárez R F, Abdel-Maksoud M. Regularized Machine Learning for System Identification of Ship Free-Running Manoeuvres from CFD-Based Synthetic Data: A Comparative Study. arXiv:2606.17121, 2026.
[30] Yoon H K, Rhee K P. Identification of hydrodynamic coefficients in ship maneuvering equations of motion by Estimation-Before-Modeling technique. Ocean Eng. 30:2379–2404, 2003.
[31] Zheng J, et al. An Unscented Kalman Filter Online Identification Approach for a Nonlinear Ship Motion Model Using a Self-Navigation Test. Machines 10(5):312, 2022.
[32] Koike H, et al. A study on the implementation of nonlinear Kalman filter applying MMG model. J. Mar. Sci. Technol., 2023.
[33] Araki M, et al. Estimating maneuvering coefficients using system identification methods with experimental, system-based, and CFD free-running trial data. Ocean Eng. 51:63–84, 2012.
[34] Luo W L, Zou Z J. Parametric identification of ship maneuvering models by using support vector machines. J. Ship Res. 53:19–30, 2009.
[35] Hu Y, et al. Identification of Ship Hydrodynamic Derivatives Based on LS-SVM with Wavelet Threshold Denoising. JMSE 9(12):1356, 2021.
[36] Xu H, Guedes Soares C. Hydrodynamic coefficient estimation for ship manoeuvring in shallow water using an optimal truncated LS-SVM. Ocean Eng. 191:106488, 2019.
[37] Xu P F, et al. A Physics-Informed Neural Network for the Prediction of Unmanned Surface Vehicle Dynamics. JMSE 10(2):148, 2022.
[38] Miyauchi Y, Maki A, Umeda N, Rachman D M, Akimoto Y. System parameter exploration of ship maneuvering model for automatic docking/berthing using CMA-ES. J. Mar. Sci. Technol. 27:1065–1083, 2022.
[39] Huang Y, et al. FFRLS-MPC: An adaptive model predictive control method for robust ship course keeping. Sci. Rep., 2026.
[40] 贾欣乐, 杨盐生. 船舶运动数学模型——机理建模与辨识建模. 大连海事大学出版社, 1999.
[41] Luo W, Li X. Measures to diminish the parameter drift in the modeling of ship manoeuvring using system identification. Appl. Ocean Res. 67:9–20, 2017.
[42] Zhao Y, et al. Identification of hydrodynamic coefficients of a ship manoeuvring model based on PRBS input. Ocean Eng. 246:110640, 2022.
[43] Alexandersson M, et al. System identification of Vessel Manoeuvring Models. Ocean Eng. 266:112940, 2022.
[44] Liu J, et al. Virtual PMM captive tests using OpenFOAM to estimate hydrodynamic derivatives and vessel maneuverability. Ocean Eng., 2023.
[45] 孙寒冰, 等. 船舶操纵水动力导数的数值求解及敏感度分析. 中国舰船研究, 2022.
[46] （上海交通大学综述）船舶操纵运动 CFD 数值模拟研究进展.
[47] ITTC Recommended Procedure 7.5-02-06-04. Uncertainty Analysis for Manoeuvring Predictions based on Captive Manoeuvring Tests.
[48] ITTC Recommended Procedures 7.5-02-06-01（Free Running Model Tests）与 7.5-04-02-01（Full Scale Manoeuvring Trials）.
[49] Ueno M, Tsukada Y. Rudder effectiveness correction for scale model ship testing（REC/RSC 方法）. Ocean Eng., 2014/2019.
[50] Gao Q, Zhou L. URANS study of scale effects on hydrodynamic manoeuvring coefficients of KVLCC2. Ocean Eng., 2018.
[51] Zhang S, et al. State-of-the-Art Review and Future Perspectives on Maneuvering Modeling for Automatic Ship Berthing. JMSE 11(9):1824, 2023.
[52] Zhang C, et al. Experimental and numerical investigations of advancing speed effects on hydrodynamic derivatives in MMG model. Ocean Eng., 2019.
[53] Brunton S, Proctor J, Kutz J. Discovering governing equations from data by sparse identification of nonlinear dynamical systems (SINDy). PNAS 113(15):3932–3937, 2016.
[54] Xu H, Hassani V, Guedes Soares C. Uncertainty analysis of the hydrodynamic coefficients estimation of a nonlinear manoeuvring model based on PMM tests. Ocean Eng. 173:450–459, 2019.
