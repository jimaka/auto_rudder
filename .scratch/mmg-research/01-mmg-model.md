# MMG 模型体系调研（调研方向 01 素材）

> 用途：《船舶MMG模型仿真可视化与模型精度优化方案调研报告》素材。
> 覆盖：MMG 由来与基本思想、三模块数学模型细节、主流扩展（4-DOF/大漂角/浅水/风浪流）、SIMMAN 基准与验证船型、与 Abkowitz/数据驱动模型对比。
> 引用约定：文中 `[n]` 对应文末"参考来源"清单。

---

## 0. 速览（可直接引用的要点）

- MMG 模型是"分离型/模块化"操纵运动模型：把船体、螺旋桨、舵三个部件的力与相互作用分别建模再叠加，$X=X_H+X_P+X_R$ 等；1977 年由日本拖曳水池会议（JTTC）下属"操纵运动数学模型研讨组"（Ship Manoeuvring Mathematical Model Group）以《MMG 报告 I–IV》首次发表，2015 年由 Yasukawa & Yoshimura 整理为"MMG 标准方法"并成为事实上的行业标准 [1][2][3]。
- 标准 3-DOF MMG 对常规船型 IMO 标准操纵（旋回、Z 形）的预报精度量级：SIMMAN 2020 统计平均误差——Z 形试验约 16%、旋回试验约 7%、总体约 11%（KVLCC2），较 SIMMAN 2014（27%/6%/16%）明显改善 [14]。
- 模型精度瓶颈不在方程形式而在参数：水动力导数、船-桨-舵干涉系数（$t_R, a_H, x_H$ 等）需由拘束模试验/CFD/系统辨识确定；SIMMAN 2008 结论指出"使用自建模试验数据的'自研'方法结果更好"、"试验大纲与数学模型必须一致"、"低 GM 船必须引入横摇第 4 自由度" [10][11]。
- 与 Abkowitz 整体型模型相比，MMG 模块化结构参数物理意义明确、可部件级替换与外推；SIMMAN 2008 未能判定两类模型优劣 [10]。当前趋势是"MMG 骨架 + 数据驱动修正"的灰箱混合建模 [4][17][23]。

---

## 1. MMG 模型的由来与基本思想

### 1.1 历史沿革

| 时间 | 事件 | 来源 |
|---|---|---|
| 1946 | Davidson & Schiff 发表操纵运动现代研究的开端性文献 | [4] |
| 1956/57 | 野本谦作（Nomoto）提出一阶/二阶响应模型（$T\dot r+r=K\delta$），成为自动舵设计基石 | [17] |
| 1964 | Abkowitz 在 Lyngby 水动力实验室讲义中提出基于 Taylor 展开的整体型模型 | [4][16] |
| 1977 | 日本拖曳水池会议（JTTC）"操纵运动数学模型研讨组"发表 MMG 报告 I–IV：报告 I（Ogawa、Koyama、Kijima，总体框架）、报告 II（Hamamoto，理论背景）、报告 III（Kasai、Yumuro，舵力及船-桨干涉）、报告 IV（Kose、Kijima，拘束模试验方法） | [2][3] |
| 1978 | Ogawa & Kasai 在 *Int. Shipbuild. Prog.* 发表 MMG 数学模型英文版，MMG 走向国际 | [3] |
| 1981/82 | Inoue 等给出水动力导数实用计算方法；Kose 提出适用于低速/港内的新模型 | [21] |
| 1984/88 | Yoshimura 发表浅水 MMG 模型（第 1 报）及低速浅水模型（第 2 报） | [20] |
| 2005–2015 | Yoshimura（2005）梳理 MMG 框架；**Yasukawa & Yoshimura（2015）发表"MMG 标准方法"**，统一记号、参数获取流程与验证案例，成为当今引用最多的 MMG 基准文献 | [1] |
| 2016–2019 | 4-DOF 横摇耦合 MMG（Fukui 等 2016；Yasukawa、Sakuno、Yoshimura 2019） | [6][7] |
| 2021–2026 | 大漂角舵速公式修正（Yasukawa 等 2021，$|\beta|>45^\circ$）；襟翼舵大漂角仿真（Okuda 等 2023a）；实船参数 CMA-ES 微调（Suyama 等 2023）；MMG+FNN 力/力矩级混合模型（Hatayama 等 2026） | [9][14][4][23] |

### 1.2 模块化（分离型）基本思想

MMG 的核心假设：作用在船上的水动力/力矩可按物理来源分解为**船体（H）、螺旋桨（P）、舵（R）**三个模块，并显式计入三者间的流体干涉 [1][4][5]：

$$
X = X_H + X_P + X_R,\qquad
Y = Y_H + Y_P + Y_R,\qquad
N = N_H + N_P + N_R
$$

（单桨船常取 $Y_P=N_P\approx 0$；外部扰动如风 $X_{W}$、浪 $X_{wave}$、拖轮/侧推 $X_{T}$ 可作为附加模块叠加 [18][19][21]。）

与把全船受力对状态量做整体 Taylor 展开的 Abkowitz 模型相比，这种结构的好处是：各部件模型可独立标定（敞水试验、舵力试验、拘束模试验）、参数有明确物理意义、更换桨/舵时只需替换对应模块 [1][24]。SIMMAN 2008 将参会方法明确区分为"模块型（如 MMG）"与"整船型（如 Abkowitz）"，但未能得出二者优劣的定论；同时指出整船型"全局系统方法对数学模型（导数）的选择非常敏感" [10]。

### 1.3 坐标系与状态量

MMG 标准记号（Yasukawa–Yoshimura 2015 体系 [1]，与大阪大学、上海交大实现一致 [4][5]）：

- **空间固定坐标系** $o_0-x_0y_0z_0$（北-东-地或任意大地系）；**船体水平固定坐标系** $o-xyz$，原点取船中（midship），$x$ 向艏、$y$ 向右舷、$z$ 向下，随船平动与回转但不随横摇/纵摇翻转 [1][6]。
- **状态量**：$u$（纵荡速度）、$v_m$（船中处横荡速度）、$r=\dot\psi$（艏摇角速度）；位姿 $p=(p_1,p_2,\psi)$。合速度 $U=\sqrt{u^2+v_m^2}$，漂角 $\beta=\arctan(-v_m/u)$。
- **控制量**：桨转速 $n_P$、舵角 $\delta$。
- 运动学关系：

$$
\dot p = R(\psi)\,\xi,\quad
R(\psi)=\begin{pmatrix}\cos\psi&-\sin\psi&0\\ \sin\psi&\cos\psi&0\\0&0&1\end{pmatrix},\quad
\xi=(u,v_m,r)^{\top}
$$

- **无因次化（prime 体系）**：力除以 $\tfrac12\rho L_{pp}dU^2$，力矩除以 $\tfrac12\rho L_{pp}^2dU^2$，质量除以 $\tfrac12\rho L_{pp}^2d$，惯量除以 $\tfrac12\rho L_{pp}^4d$，速度除以 $U$，角速度 $r'=rL_{pp}/U$ [4][5]。

---

## 2. 三自由度操纵运动方程（完整表达）

刚体动力学给出纵荡/横荡/艏摇三方程（含重心偏离船中 $x_G$ 的耦合项）[1][4][5]：

$$
\boxed{
\begin{aligned}
(m+m_x)\dot u - (m+m_y)\,v_m r - x_G m r^2 &= X_H + X_P + X_R\\
(m+m_y)\dot v_m + (m+m_x)\,u r + x_G m\dot r &= Y_H + Y_P + Y_R\\
(I_{zG}+x_G^2 m+J_{zz})\dot r + x_G m(\dot v_m + u r) &= N_H + N_P + N_R
\end{aligned}}
$$

其中 $m$ 为船体质量，$m_x, m_y$ 为纵/横荡附加质量，$I_{zG}$ 为过重心竖轴的惯量矩，$J_{zz}$ 为艏摇附加惯量矩。附加质量量级（实船/肥大型船）：$m_x'\approx 0.01$，$m_y'\approx 0.17$，$J_{zz}'\approx 0.01$（大阪大学 83 m 集装箱船实例值 [4]）。左端质量阵可写成

$$
M=\begin{pmatrix}m+m_x&0&0\\0&m+m_y&x_Gm\\0&x_Gm&I_{zG}+x_G^2m+J_{zz}\end{pmatrix},
\qquad \dot\xi = M^{-1}\big(F(\xi,\delta,n_P)+\text{离心力项}\big)
$$

即仿真内核的标准状态空间形式 [4]。

---

## 3. 各模块数学模型细节

### 3.1 船体水动力：多项式模型

裸船体受力取为 $v_m'$、$r'$ 的三阶多项式（MMG 标准形式 [1][5]；Yasukawa–Yoshimura 原文以 $(\beta,r')$ 为自变量，记号 $X_{\beta\beta}'$ 等，两种记号在小漂角下等价，$\beta\approx -v_m'$）：

$$
\begin{aligned}
X_H &= \tfrac12\rho L_{pp}dU^2\,X_H'(v_m',r'),&
X_H' &= -R_0' + X_{vv}'v_m'^2 + X_{vr}'v_m'r' + X_{rr}'r'^2 + X_{vvvv}'v_m'^4\\
Y_H &= \tfrac12\rho L_{pp}dU^2\,Y_H'(v_m',r'),&
Y_H' &= Y_v'v_m' + Y_r'r' + Y_{vvv}'v_m'^3 + Y_{vvr}'v_m'^2r' + Y_{vrr}'v_m'r'^2 + Y_{rrr}'r'^3\\
N_H &= \tfrac12\rho L_{pp}^2dU^2\,N_H'(v_m',r'),&
N_H' &= N_v'v_m' + N_r'r' + N_{vvv}'v_m'^3 + N_{vvr}'v_m'^2r' + N_{vrr}'v_m'r'^2 + N_{rrr}'r'^3
\end{aligned}
$$

要点：
- $R_0'$ 为直航阻力系数；线性导数 $Y_v',N_v',Y_r',N_r'$ 决定航向稳定性（稳定判据涉及 $N_v'(Y_r'-m_x')-Y_v'N_r'$ 的符号），三阶项决定大舵角旋回等非线性行为 [1]。
- 导数由斜拖试验（OTT）与回转臂试验（CMT）按最小二乘拟合，或由虚拟拘束模试验（CFD/PMM）获得 [5]。
- 部分实现给 $X_H'$ 增加 $X_{vvvr}'v_m'^3r'$ 项（大阪大学方案）[4]；奇偶性约束：$X_H'$ 关于 $(v_m',r')$ 取偶项为主，$Y_H',N_H'$ 取奇项为主。

### 3.2 螺旋桨推力模型：$J$–$K_T$ 体系

$$
X_P = (1-t_P)\,T,\qquad
T = \rho n_P^2 D_P^4 K_T(J_P),\qquad
J_P = \frac{u(1-w_P)}{n_P D_P},\qquad
K_T(J_P) = k_2J_P^2 + k_1J_P + k_0
$$

- $t_P$：推力减额系数（实例值约 0.08–0.22）；$K_T$ 多项式系数 $k_0,k_1,k_2$ 由**桨敞水特性曲线**最小二乘拟合 [4][5]。
- 操纵中桨盘伴流分数随来流角变化，MMG 标准修正（Yasukawa–Yoshimura 2015 [1]，上海交大实现同式 [5]）：

$$
\frac{1-w_P}{1-w_{P0}} = 1+\big(1-e^{-C_1|\beta_P|}\big)(C_2-1),\qquad
\beta_P = \beta - x_P'r'
$$

  其中 $\beta_P$ 为桨盘几何来流角；单桨船伴流关于 $\beta_P$ 不对称，$C_2$ 在 $\beta_P$ 正/负侧取不同值 [5]。大阪大学另用等价形式 $w_P=w_{P0}\exp(C_w\beta_P^2)$（$C_w=-2.0$）[4]。
- 扭矩用于主机/转速建模：$Q_P=\rho n_P^2D_P^5K_Q(J_P)$（如需推进轴系动态）[1]。
- 双桨或矢量桨需在 $Y_P,N_P$ 中计入横向分量（大阪大学对襟翼舵船用 $C_{PY}(\phi_P),C_{PN}(\phi_P)$ 拟合桨侧向力，$\phi_P=\arctan(u_P/(0.7\pi n_PD_P))$）[4][9]。

### 3.3 舵力模型与操纵性参数 $t_R,\ a_H,\ x_H$

MMG 舵模型是"舵升力 + 船舵干涉"结构（标准形式 [1][5]）：

$$
\boxed{
\begin{aligned}
X_R &= -(1-t_R)F_N\sin\delta\\
Y_R &= -(1+a_H)F_N\cos\delta\\
N_R &= -(x_R+a_Hx_H)F_N\cos\delta
\end{aligned}}
$$

舵正法向力：

$$
F_N = \frac12\rho A_R U_R^2\,f_\alpha\sin\alpha_R,\qquad
f_\alpha = \frac{6.13\Lambda}{\Lambda+2.25}\ \text{（Fujii–Tsuda 公式）}
$$

舵来流速度/来流角：

$$
U_R=\sqrt{u_R^2+v_R^2},\qquad
\alpha_R = \delta-\tan^{-1}\frac{v_R}{u_R}\ (\approx \delta-\gamma_R\beta_R)
$$

$$
u_R = \varepsilon\,u(1-w_P)\sqrt{\eta\left[1+\kappa\left(\sqrt{1+\frac{8K_T}{\pi J_P^2}}-1\right)\right]^2+(1-\eta)},\qquad
v_R = \gamma_R\,U\,\beta_R,\qquad
\beta_R = \beta - l_R'r'
$$

参数物理意义与典型值（大阪大学 83 m 集装箱船，$L_{pp}=83.0$ m，实船 [4]；记号定义见 [5][6]）：

| 参数 | 物理意义 | 实例值 | 备注/来源 |
|---|---|---|---|
| $t_R$ | 操舵阻力减额系数（舵阻力与船体相互干涉） | $-0.058$ | $t_R,a_H,x_H$ 合称"船-舵干涉系数" [4][5] |
| $a_H$ | 舵力增额系数（操舵诱导的船体附加侧力 / $F_N$） | $0.158$ | 同上 |
| $x_H'$ | 附加侧力作用点纵坐标（$/L_{pp}$） | $-0.605$ | $x_R'\approx-0.5$ 为舵位置 |
| $\varepsilon$ | 舵/桨处伴流分数之比 | $1.27$ | 与 $\kappa$ 由舵力试验确定 [5] |
| $\kappa$ | 桨尾流加速经验常数 | $0.5$ | $u_R$ 公式中 |
| $\eta=D_P/H_R$ | 桨径/舵高比 | 依船型 | 决定尾流覆盖舵面比例 |
| $\gamma_R$ | 整流系数（船体尾流对舵侧向来流的整流作用） | $\gamma_{Rp}=0.483$ / $\gamma_{Rn}=0.172$ | 左/右舷不对称，分段取值 [4][5] |
| $l_R'$ | 舵有效位置纵坐标（$/L_{pp}$） | $-0.888$ | $\beta_R=\beta-l_R'r'$ |
| $\Lambda$ | 舵展弦比 | $H_R^2/A_R$ | $f_\alpha$ 由 $\Lambda$ 估算 |
| $f_\alpha$ | 舵升力梯度系数 | 2.4 左右（实例 $f_{\alpha0}=2.411$） | Fujii 公式 [5][9] |

舵力分解的物理图像：操舵产生舵升力 $F_N$，其横向分量经 $(1+a_H)$ 放大（船舵干涉在船体上诱导附加侧力）、纵向分量经 $(1-t_R)$ 折减；转船力矩由舵力臂 $x_R$ 与附加侧力臂 $a_Hx_H$ 合成。**$t_R,a_H,x_H$ 三个干涉系数是 MMG 区别于经验公式法的关键，也是实船尺度效应最敏感、最难确定的参数**（雷诺数效应未完全明确，常需实船数据微调 [4]）。

---

## 4. 主流扩展

### 4.1 4-DOF 横摇耦合 MMG

动机：高 $Fn$、低 $\overline{GM}$ 船（集装箱船、PCC）旋回中横倾显著，横摇通过（i）改变水线面与水下型线影响水动力导数、（ii）横倾力矩直接改变平衡姿态，反作用于操纵性；SIMMAN 2008 已明确指出"对低 GM 船必须计入第 4 自由度" [10]。4-DOF 模型在 3-DOF 方程上增加横摇方程（Yasukawa–Sakuno–Yoshimura 2019 [6]；Fukui 等 2016 [7]）：

$$
(I_{xx}+J_{xx})\ddot\phi + K_{\dot\phi}\dot\phi + K_{\dot\phi\dot\phi}\dot\phi|\dot\phi| + \rho g\nabla\,\overline{GM}\,\phi = K_H + K_R\ (+K_{W})
$$

- 船体横摇力矩由"横荡力 × 垂向作用点"估算：$K_H = z_H\cdot Y_H$（$z_H$ 随工况而变：纯横荡时 $z_H'>0$，纯艏摇时 $z_H'<0$ 即作用点在水线面之上）[6]；
- 舵产生横倾力矩 $K_R=-(1+a_H)F_N\cos\delta\cdot z_R$；水动力导数随横倾角变化 $Y_v'(\phi),N_v'(\phi)$ 等，横摇相关导数用基于 4 条船模数据的经验公式估算 [6]；
- 验证：PCC 船模变 $\overline{GM}$ 旋回仿真与自航模试验吻合，"精度足以实用" [6]；KCS 不同航速旋回/Z 形验证（Okuda 等 2023，Ocean Eng.）[8]。
- 折中方案"3+1DOF"：先用 3-DOF 解 $(u,v,r)$，再静平衡解 $\phi$；KVLCC2 类高 GM 船横倾 $<0.5^\circ$ 时 3-DOF 已足够，KCS 类低 GM 船在大侧向力下 4-DOF 与 3-DOF 的帆诱导阻力预报相差可达一倍（9.8%→20.3%）[24]。

### 4.2 大漂角与低速/港内操纵模型

- **适用范围**：标准 MMG 多项式船体力由 $|\beta|\le 20^\circ$、$|r'|\le 0.3$ 的 OTT/CMT 拟合，超出此范围误差增大；舵力部分原模型适用于 $|\beta|<45^\circ$，大漂角下整流系数不再是常数，Yasukawa 等（2021）提出改进的舵纵向来流速度公式以覆盖 $|\beta|>45^\circ$ [14]。
- **大漂角物理**：大 $\beta$ 下船体横向力由"横流阻力（cross-flow drag）"主导，$Y_H \propto |v_m|v_m$ 型非线性增强；襟翼舵船大漂角仿真与自航模试验验证见 Okuda 等（2023a，MEGURI 2040 项目）[9]。
- **低速/港内**：$U\to 0$ 时以 $U^2$ 无因次化的体系病态，且伴流/舵速主要由桨转速决定（$u_R^{**}=0.7\pi n_PD_P\cdot u_{R0}$ 形式的保底项）[4]；Yoshimura 等（2009，MARSIM）提出"海洋-港内统一操纵模型"，低速段采用专门的速度基准与系数；大阪大学靠离泊模型在此基础上叠加侧推、拖轮力 $X_T$ 与低速修正 [20][21][4]。

### 4.3 浅水修正

- 浅水使水动力导数显著增大且强非线性化（附加质量、横流阻力随 $h/T$ 减小而增）；浅水 MMG 由 Yoshimura（1984 深水/浅水模型，1988 低速浅水第 2 报）奠基，导数表达为水深吃水比 $h/T$ 的函数 [20]。
- SIMMAN 2014 起将浅水纳入标准验证：KVLCC2/KCS 在 20% 龙骨下富裕水深（UKC，约 $h/T=1.2$）的拘束模与自航模试验（FHR/BSHC）[12][13]；SIMMAN 2020 设置 KVLCC2、KCS 浅水工况（$h/T=1.2$）[13][14]。
- 量级感知：CFD 与试验均表明 $h/T=1.2$ 时 KCS 的旋回纵距、战术直径可达深水的 2 倍以上 [14]；FHR 为 KVLCC2/KCS 建立的 2018 版浅水数学模型可复现 20% UKC 下 Z 形与 35° 旋回（含中性舵角约 $1.9^\circ$ 的压舵现象）[13]。

### 4.4 风、浪、流扰动模型

- **风**：Fujiwara–Ueno–Nimura（1998）回归公式是 MMG 框架的标配风模块 [18]：

$$
X_W=\tfrac12\rho_A A_T U_{RW}^2\,C_{WX}(\psi_{RW}),\quad
Y_W=\tfrac12\rho_A A_L U_{RW}^2\,C_{WY}(\psi_{RW}),\quad
N_W=\tfrac12\rho_A A_L L_{OA} U_{RW}^2\,C_{WN}(\psi_{RW})
$$

  $A_T,A_L$ 为水线上正/侧投影面积，风压系数 $C_{WX},C_{WY},C_{WN}$ 按相对风向角 $\psi_{RW}$ 的奇偶谐波拟合 [18][27]。
- **浪**：操纵时间尺度（分钟级）上忽略一阶振荡波力、只保留**二阶平均波浪漂移力**作为外加慢变力 $X_{wave},Y_{wave},N_{wave}$ 叠加进 MMG 三方程（Nonaka 1990；Yasukawa 2006 不规则波中旋回仿真与试验吻合）[19]；漂移力数据库可预先按航速/波向/波频计算并插值（KVLCC2 不规则波自航模试验验证，精度足够实用）[12]。
- **流**：将运动学速度替换为对水相对速度 $u_r=u-u_c$ 等（定常流等效为轨迹坐标系漂移）；非均匀流/潮流梯度需额外修正。
- 综合环境扰动下的 MMG 应用实例：VLCC 恶劣天气操纵性（Yasukawa 等 2017）、自动离靠泊轨迹规划（Maki、Miyauchi、Suyama 等，大阪大学）[4][27]。

---

## 5. 标准验证船型与 SIMMAN 基准

### 5.1 标准船型

| 船型 | 类型/主尺度 | 特点 | 出处 |
|---|---|---|---|
| KVLCC1 | 1997 型 VLCC，$L\approx320$ m（MOERI/KRISO 设计） | 驳船式尾部型线（偏 V 型），**航向不稳定环更大**，用于检验模型对不稳定船的预报 | [10][11] |
| KVLCC2 | 同上主尺度 | 尾部型线偏 U 型，稳定性好于 KVLCC1；SIMMAN 提交数最多的基准（2008 年 21 份自由操纵预报） | [10][11] |
| KCS | 1997 型集装箱船，$L\approx230$ m（MOERI/KRISO） | 低 GM、横摇耦合显著，24 kn 高速 | [10] |
| DTMB 5415 / 5415M | 1980 年海军水面战斗舰预研船型，$L\approx142$ m，双桨双舵、球鼻艏声呐罩、方艉 | 航向稳定船；30 kn、舵速 9°/s 的快响应工况 | [10] |
| ONR Tumblehome（ONRT） | 美国海军研究办公室内倾舷侧（tumblehome）系列船型 | SIMMAN 2020 新增（首见于 Tokyo 2015 CFD 研讨会）；公开试验数据较 5415M 少 | [13] |

（以上船型均无对应实船，属纯基准几何；KVLCC 模型先后由 MOERI 1:58、NMRI 1:110、INSEAN 1:45.71 建造并在 MARIN/HSVA/CTO 等池做自航模试验 [10]。）

### 5.2 SIMMAN 研讨会沿革与结论

| 项目 | SIMMAN 2008 | SIMMAN 2014 | SIMMAN 2020 |
|---|---|---|---|
| 时间/地点 | 2008.4.14–16，哥本哈根（FORCE Technology, Lyngby 主办） | 2014.12，丹麦 | 原定 2020.4.6–8 韩国仁川松岛（KRISO 主办），因疫情推迟：2022.7 线上环节，2023.7.17–19 韩国实体会议，论文集 2024 出版 |
| 基准船 | KVLCC1、KVLCC2、KCS、5415 | KVLCC2、KCS、5415M，**新增浅水工况** | KCS、KVLCC2、**ONRT（新增）**；KVLCC2/KCS 浅水 $h/T=1.2$；KCS/ONRT **波浪中自航** |
| 规模 | 68 人、37 机构、14 国；自由操纵提交 64 份（KVLCC1 22、KVLCC2 21、KCS 11、5415 10）+ 拘束运动 CFD 提交 16 份 | 接续 2008，更新基准数据集 | 系统法与 CFD 法盲比 |
| 主要结论 | 系统法（含 MMG 类）"有能力预报常规船型 IMO 操纵"；自研数据链的方法结果更好；试验大纲须与数学模型一致、避免外推；低 GM 船必须计横摇；MMG vs Abkowitz 无定论；经验公式法仅限适用船型 | 浅水 Z 形 20°/5° 是有区分度的工况，10°/2.5° 不佳；需要浅水旋回试验数据 | 见下表误差统计；数据集按 2014 建议更新 |

来源：[10][11][12][13][14][15]。

### 5.3 预报精度量级（系统法/MMG 类）

30 届 ITTC 操纵性委员会对 SIMMAN 2020 与 2014 的统计对比（KVLCC2，平均预报误差）[14]：

| 指标 | SIMMAN 2020 | SIMMAN 2014 |
|---|---|---|
| Z 形试验误差 | **16%** | 27% |
| 旋回试验误差 | **7%** | 6% |
| 总体平均 | **11%** | 16% |

解读：十余年间 Z 形（强非线性、对导数与舵模型最敏感）误差下降约 40%，旋回误差稳定在 6–7% 量级；**MMG 类系统法的工程精度大致为"旋回 5–10%、Z 形 15–20%"**，且高度依赖参数获取质量。SIMMAN 2008 的定性结论至今仍成立：参数来源一致性 > 模型形式 [10][14]。

---

## 6. MMG vs Abkowitz vs 数据驱动模型

| 维度 | MMG（分离型/模块型） | Abkowitz（整体型） | 纯数据驱动（黑箱） |
|---|---|---|---|
| 思想 | 船/桨/舵分别建模+干涉系数叠加 [1] | 全船力对 $(u,v,r,\delta,n)$ 在直航平衡点三阶 Taylor 展开，截断三阶以上项 [16][17] | ANN/SVM/GP/RNN 直接从试验/实船数据学习输入-输出映射 [4][17] |
| 参数规模 | 每船约 20–40 个（导数+干涉系数），物理意义明确 | 数十至上百个（扩展版可超 200 [4]），多数无直接物理意义 | 网络权重，无量纲可解释性 |
| 参数获取 | 拘束模试验（OTT/CMT/PMM）、桨敞水+舵力试验、经验公式、虚拟试验（CFD）[5] | 主要靠系统辨识（EKF/LS/MLE/GA）从自由自航模或实船试航数据反演 [16][17] | 需要覆盖工况面的大量训练数据（随机输入激励）[4] |
| 外推能力 | 较好（模块化+物理约束，可部件级替换） | 差（超出辨识包线不可靠；SIMMAN 2008：全局法对导数选择极敏感 [10]） | 最差，内插有效、外推危险 |
| 尺度效应处理 | 有成熟外推流程（摩擦阻力、直航伴流三维外推；其余参数尺度效应未完全明确）[4] | 与 MMG 同病 | 需实船数据再训练 |
| 典型代表 | Yasukawa–Yoshimura 2015 标准方法 [1] | Abkowitz 1964/1980 [16] | Zhang & Zou（ε-SVR）、Moreira & Soares（ANN）、LSTM/RNN 系列 [17] |
| 定位 | 设计阶段预报、自动舵/运动控制仿真、基准验证 | 系统辨识研究、与 MMG 互补的验证工具 | 实船在线建模、数字孪生的修正项 |

**当前趋势是灰箱混合**：保留 MMG 物理骨架，用数据驱动手段修正参数或残差——Suyama 等（2023）用 CMA-ES 以实船旋回数据微调 MMG 的 12 个参数（含 $t_R,a_H,x_H',\varepsilon,\kappa,\gamma_R$），试验集精度稳定提升但探索半径过大（$a_r=0.6$）出现过拟合 [4]；Hatayama 等（2026）在力/力矩层面将 MMG 与前馈神经网络集成并加输出约束 [23]；系统辨识综述（Xu & Guedes Soares 2025）系统比较了各模型与辨识方法的组合 [17]。

---

## 7. 对本项目（仿真可视化与精度优化）的启示

1. **模型升级路径**：本仓库仿真对象目前为一阶 Nomoto 响应模型 + 舵机一阶惯性/限幅（`control/sim/nomoto_plant.h`：$T\dot r+r=K(\delta_{act}+\text{disturb})$）。Nomoto 是线性化水动力模型在"舵角→艏向"通道的低阶近似，其 $K$、$T$ 可由 MMG 线性导数解析导出；按本报告的 MMG 三方程 + 三模块力模型即可将仿真内核升级为非线性 MMG，直接复用第 2–3 节公式与第 3.3 节参数表。
2. **精度优化抓手在参数而非方程形式**：SIMMAN 结论与实船微调研究一致——优先建设"参数标定-微调"工具链（拘束试验/CFD → 初值，实船数据 → CMA-ES 类微调），并限定探索范围防止过拟合 [4][10][14]。
3. **可视化应分层呈现模块力**：MMG 的模块化天然支持按 $X_H/X_P/X_R$ 分解绘制受力贡献、按 $(\beta,r')$ 绘制水动力曲面、按 $J$–$K_T$ 绘制桨工况点——这些是报告"仿真可视化"部分的直接素材。
4. **基准验证建议**：用 KVLCC2（YY2015 公开全套参数 [1][24]）或 KCS（Okuda 2023 参数 [8][24]）复现 35° 旋回与 10°/10°、20°/20° Z 形试验，以 SIMMAN 统计误差量级（旋回 ~7%、Z 形 ~16%）作为自家内核的验收参照 [14]。

---

## 参考来源

1. Yasukawa H, Yoshimura Y. *Introduction of MMG standard method for ship maneuvering predictions*. J. Mar. Sci. Technol. 20(1):37–52, 2015. https://doi.org/10.1007/s00773-014-0293-y （书目页：https://jglobal.jst.go.jp/detail?JGLOBAL_ID=201502245772801612 ）
2. Ogawa A, Koyama T, Kijima K. *MMG Report-I, on the mathematical model of ship manoeuvring*. Bull. Soc. Naval Archit. Jpn. 575:22–28, 1977（报告 II–IV 同卷 577/578 号；引文见 [1] 书目页与 https://ftp.idu.ac.id/wp-content/uploads/ebook/tdg/ADVANCED%20MATERIAL%20DESIGN/Engineering%20Applications%20for%20New%20Materials%20and%20Technologies%20(%20PDFDrive%20).pdf ）
3. Ogawa A, Kasai H. *On the mathematical model of manoeuvring motion of ships*. Int. Shipbuild. Prog. 25(292):306–319, 1978.（引自 https://www.mdpi.com/2077-1312/7/3/72 及 [2]）
4. Suyama R, Matsushita R, Wakita K, Maki A. *Parameter fine-tuning method for MMG model using real-scale ship data*. arXiv:2312.04224, 2023. https://arxiv.org/html/2312.04224v1 （完整 MMG 方程与参数实例值）
5. （上海交通大学）*Assessment of CFD-Based Ship Maneuvering Predictions Using Different Propeller Modeling Methods*. J. Mar. Sci. Eng. 10(8):1131, 2022. https://www.mdpi.com/2077-1312/10/8/1131 （MMG 标准方程、$t_R/a_H/x_H$ 定义、伴流修正公式）
6. Yasukawa H, Sakuno R, Yoshimura Y. *Practical maneuvering simulation method of ships considering the roll-coupling effect*. J. Mar. Sci. Technol. 24(4):1280–1296, 2019. https://link.springer.com/article/10.1007/s00773-019-00625-4
7. Fukui Y, Yokota H, Yano H, Kondo M, Nakano T, Yoshimura Y. *4-DOF mathematical model for manoeuvring simulation including roll motion*. JASNAOE 24:167–179, 2016. https://www.semanticscholar.org/paper/4-DOF-Mathematical-Model-for-Manoeuvring-Simulation-Fukui-Yokota/6829255f60e2dcb4518fc7a2f9e4cad57e1b395e
8. Okuda R, Yasukawa H, Matsuda A. *Validation of maneuvering simulations for a KCS at different forward speeds using the 4-DOF MMG method*. Ocean Eng. 284:115174, 2023. https://ui.adsabs.harvard.edu/abs/2023OcEng.28415174O/abstract
9. Okuda R, Yasukawa H, Yamashita T, Matsuda A. *Maneuvering simulations at large drift angles of a ship with a flapped rudder*. Appl. Ocean Res. 135:103567, 2023. https://www.sciencedirect.com/science/article/pii/S0141118723001086
10. SIMMAN 2008 Proceedings 章节 *Validation of Simulations & Benchmark Data: SIMMAN 2008*. https://1library.net/article/validation-of-simulations-amp-benchmark-data-simman.yekgjv1y ；官网 http://www.simman2008.dk/
11. Stern F, Agdrup K, Kim S Y, et al. *Experience from SIMMAN 2008—The First Workshop on Verification and Validation of Ship Manoeuvering Simulation Methods*. J. Ship Res., 2011.（摘要页：https://xueshu.baidu.com/usercenter/paper/show?paperid=be9e2813ff90bf20c0bc64241c486301 ）
12. 第 28 届 ITTC 操纵性委员会最终报告（含 SIMMAN 2014 综述与波浪中 MMG 验证）. https://www.ittc.info/media/7801/6-manoeuvring-committee.pdf
13. Delefortrie G, Eloot K, Mostaert F. *SIMMAN 2020 – Sub report 1: Computed or submitted EFD based cases*. Flanders Hydraulics Research. https://www.vliz.be/imisdocs/publications/67/340567.pdf ；官网 https://www.simman2020.kr/
14. 第 30 届 ITTC 操纵性委员会报告（SIMMAN 2020 综述与 2020/2014 误差对比表，2024）. https://ittc2024.org/wp-content/uploads/2024/08/Report-of-the-Manoeuvring-Committee.pdf
15. ITTC Recommended Procedure 7.5-02-06-06 *Benchmark Data for Validation of Manoeuvring Predictions*. https://www.ittc.info/media/11874/75-02-06-06.pdf
16. Abkowitz M A. *Measurement of hydrodynamic characteristics from ship maneuvering trials by system identification*. SNAME Trans. 88:283–318, 1980. https://trid.trb.org/View/157366
17. Xu H, Guedes Soares C. *Review of System Identification for Manoeuvring Modelling of Marine Surface Ships*. J. Mar. Sci. Appl., 2025. https://html.rhhz.net/jmsa/html/20250301.htm （Springer PDF: https://link.springer.com/content/pdf/10.1007/s11804-025-00681-w.pdf ）
18. Fujiwara T, Ueno M, Nimura T. *Estimation of wind forces and moments acting on ships*. J. Soc. Naval Archit. Jpn. 183:77–90, 1998.（引自 https://arxiv.org/html/2106.02459v2 参考文献）
19. （波浪中 MMG）*Estimation of full-scale ship manoeuvrability in adverse weather using free-running model test*. Ocean Eng., 2022. https://www.sciencedirect.com/science/article/pii/S0029801820305722 ；Yasukawa H. *Simulation of ship maneuvering in waves (1st Report: Turning motion)*. JASNAOE 4:127–136, 2006（引自 https://link.springer.com/content/pdf/10.1007/s42241-026-0029-6.pdf 参考文献）
20. Yoshimura Y. *Mathematical model for the manoeuvring ship motion in shallow water*. J. Kansai Soc. Nav. Archit. Jpn. 200:41–51, 1984；第 2 报（低速）210:77–84, 1988.（引自广岛大学学术库 https://ir.lib.hiroshima-u.ac.jp/50475/files/34027 参考文献）
21. Yoshimura Y, Nakao I, Ishibashi A. *Unified Mathematical Model for Ocean and Harbour Manoeuvring*. MARSIM 2009.（同上引文页；大阪大学港内操纵模型 http://www.naoe.eng.osaka-u.ac.jp/~hase/cv/papers/044.pdf ）
22. Bickert F, Gentaz L, Babarit A. *Effect of Wind Propulsion Systems on Sail-Induced Resistance, Rudder Angle and Heel Angle for the KVLCC2 and the KCS Vessels*. J. Sailing Technol. 11(01), 2026. https://hal.science/hal-05491955v1/file/sname-jst-2026-01.pdf （3DOF/3+1DOF/4DOF 对比与 KVLCC2/KCS 参数出处）
23. Hatayama K, et al. *Proposing a hybrid ship maneuvering model through force/moment-level integration of MMG and FNN with output constraints*. J. Mar. Sci. Technol., 2026. https://link.springer.com/article/10.1007/s00773-026-01115-0
24. Sawada R, et al. *Perspective on the Marine Simulator for Autonomous Vessel Development*. arXiv:2407.19673, 2024. https://arxiv.org/html/2407.19673v1 （大阪大学船舶模拟器：MMG+Fujiwara 风+浪模块的工程实现）
25. 沈灿良, 刘康. *MMG分离建模在船舶操纵性能提升中的作用分析*. 舰船科学技术 47(11), 2025. http://jckxjs.xml-journal.net/cn/article/id/4372583e-ff24-4e2e-8de7-826312915b94
26. *船舶操纵水动力导数的数值求解及敏感度分析*（MMG 分离型方程中文表达）. https://www.sciengine.com/doi/pdfView/49DA02B9E6074081AE3ABE3354100BDA
27. （中文综述视角）*智能船舶远程驾驶控制技术研究现状与趋势*. 中国舰船研究. https://www.xn--fiqs8sd02az8bs9ntb.com/cn/article/pdf/preview/10.19693/j.issn.1673-3185.01939.pdf
