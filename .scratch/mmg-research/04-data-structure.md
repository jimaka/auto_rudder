# MMG 模型精度优化调研（四）：数据来源与模型结构改进

> 调研日期：2026-10-22。主题：围绕 MMG（Manoeuvring Mathematical Model Group）操纵性模型，调研水动力数据的获取途径、尺度效应修正、模型结构扩展、物理-数据混合建模方法，以及验证与不确定性量化规程。文末附参考来源清单。

---

## 1. 数据获取途径：成本 / 精度 / 周期对比

MMG 模型仿真的精度上限由水动力导数（hydrodynamic derivatives）的精度决定 [17]。主流数据获取途径有四类：拘束模型试验（captive test）、自航模试验（free-running test）、实船试航/营运数据、CFD 虚拟拘束试验。

### 1.1 拘束模型试验（旋臂水池 / PMM）

- **原理**：平面运动机构（Planar Motion Mechanism, PMM）安装在拖曳水池拖车（或旋臂水池旋臂）上，强迫船模执行规定的水平面运动（斜航 static drift、纯横荡 pure sway、纯摇首 pure yaw、摇首+斜航组合 yaw-and-drift），用多分量天平测量力/力矩，再经 Fourier 级数重构与最小二乘回归解耦出水动力导数 [1][8][22]。纯横荡试验可将艏摇-横荡的非线性耦合项解耦，这是 PMM 相对自由自航试验的核心优势 [22]。
- **地位**：Chislett & Strøm-Tejsen 首次用 PMM 系统确定水动力导数后，PMM 成为评估船舶操纵性"最流行的方法" [1][8]；旋臂水池（rotating arm）擅长稳态回转导数（$Y_r, N_r$ 类），与 PMM 互补 [22]。
- **优点**：运动变量完全可控、可逐类解耦导数；可控制风浪流扰动并评估其对导数的影响 [22]；数据质量高，是 SIMMAN 研讨会指定的基准数据来源 [5][6]。
- **缺点**：水池与 PMM 设备昂贵、排期长（通常数周到数月排期 + 数周试验）；只能做模型尺度，存在尺度效应；ITTC 不确定度规程 7.5-02-06-04 列举了 PMM 试验的不确定性来源：船模制造/配载误差、机构几何间隙与弹性变形、控制设定误差、测力计非线性与迟滞、水池残余流场与池壁效应、AD 转换与滤波、Fourier 拟合阶次选择等 [8]。
- **精度参考**：CFD 与 PMM 试验对比中，线性水动力导数误差通常在 10% 以内、非线性导数误差约 20%，即"国际同等预报水平"（中国船舶 CFD 综述数据）[24]。

### 1.2 自航模试验（free-running model tests）

- **原理**：自航船模在水池或开阔湖面执行与实船相同的标准操纵（回转、Z 形、停船），用 GPS/陀螺记录轨迹，直接或经系统辨识反演操纵性参数 [7][9]。ITTC 规程 7.5-02-06-01 规定其目的是"直接预报实船操纵特性" [9]。
- **优点**：直接给出操纵指标（战术直径、超越角等），试验结果可直接与 IMO MSC.137(76) 衡准比对；配合 EKF 等辨识算法可从自由航行数据反演 Abkowitz/MMG 模型参数（Hwang 1980 年即已用 EKF 从海试数据辨识修正 Abkowitz 模型）[10][11]。
- **缺点**：无法像 PMM 那样控制单一运动变量，导数间存在多重共线性（multicollinearity），参数辨识需专门处理 [10]；模型自航点与实船不同（船模摩擦阻力占比大、桨负荷高），尺度效应使结果直接外推到实船存在偏差 [7][23]。

### 1.3 实船试航与营运数据

- **试航（sea trial）**：ITTC 规程 7.5-04-02-01 规定全尺度操纵试验项目 [26]。优点是零尺度效应、结果权威；缺点是每船只能做有限工况、环境不可控、测量噪声大，且试航数据稀缺导致"操纵仿真模型验证长期受限" [5]。基于试航数据的参数微调已成为实用路线：Suyama 等提出用 CMA-ES 全局优化在实船操纵时序数据上对 MMG 模型的 12 个目标参数同时微调（将搜索范围约束在既有参数值邻域内保证物理合理性），所有算例的仿真精度均获改善 [19]。
- **营运数据（AIS / 船载监测）**：成本低、数据量大，适合数据驱动建模与在线辨识；但激励不充分（营运船多为满载、小舵角工况，"基于不充分激励信号的满负荷非线性系统辨识问题"）[21]，且噪声与缺失值多，需 EKF+RTS 平滑等降噪手段 [10]、随机操纵/多步损失等训练技巧 [3][12]。

### 1.4 CFD 虚拟拘束试验（虚拟数值水池）

- **原理**：用 RANS/URANS 求解器数值复现 PMM/旋臂试验工况，对力时历做同样的 Fourier 分解提取导数，再代入 MMG 做操纵预报——即"虚拟拘束试验"（virtual captive model test）[1][2][4]。主流工具：OpenFOAM [1]、STAR-CCM+ [2]、CFDShip-Iowa（Simonsen 等对 KCS 静/动态 PMM 的数值模拟）[24]。
- **定量精度**：
  - Liu 等（2023）用 OpenFOAM 对 KCS 裸船体做虚拟 PMM 试验，用单次运行（SR）法提取导数后代入 MMG 预报回转圈，**Fr = 0.201 时回转直径与模型试验相差 < 4%**；并发现导数应在目标航速对应的 Fr 下提取，否则误差显著增大 [1]。
  - Du 等（2022）基于 CFD 虚拟拘束试验 + MMG 的系统预报流程被 Springer 期刊报道，验证可行 [2]。
  - 中国学者对 DTMB5415 的数值 PMM 研究表明：线性导数与试验误差 <10%、非线性导数 <20%，结合四自由度 MMG 的回转/Z 形仿真与自航试验吻合，"满足工程应用精度同时大大减少计算成本" [25]。
- **计算成本量级**：系统级（MMG）150 s 仿真在 i7 上约 50 s 完成；同船型 CFD 直接模拟 19 s 物理时间需 Xeon E5 上约 225 h [14]。即 CFD 直接模拟比 MMG 慢约 3~4 个数量级——**CFD 用于"离线产导数"、MMG 用于"在线快仿真"是当前主流分工** [14]。
- **优势场景**：浅水/斜底、岸壁效应等水池难以布置的工况可用 CFD 数值水池完成（如 KCS 在 H/T=1.2 浅水的纯摇首 CFD 研究）[16]；设计早期无船模时即可预估操纵性 [25]。

### 1.5 四类途径对比表

| 途径 | 单次成本 | 典型周期 | 数据精度/性质 | 主要风险 |
|---|---|---|---|---|
| 拘束模试验（PMM/旋臂） | 高（水池档期+船模制造） | 数月（含排期） | 高，可解耦全部导数 [22] | 尺度效应；设备/滤波引入不确定性 [8] |
| 自航模试验 | 中（船模+湖试/水池） | 数周 | 中；直接得操纵指标，导数需辨识 [9][10] | 尺度效应；共线性；激励设计敏感 |
| 实船试航/营运数据 | 试航高、营运数据低 | 试航数天；营运数据长期积累 | 试航权威但工况少；营运数据噪声大 [5][21] | 环境不可控；激励不充分 |
| CFD 虚拟拘束试验 | 低~中（算力） | 数天~数周（网格+计算） | 线性导数误差 <10%、非线性 <20% [24][25] | 湍流模型/网格敏感；导数需按目标 Fr 提取 [1] |

---

## 2. 尺度效应与船-桨-舵干扰修正

### 2.1 尺度效应的物理来源

Froude 相似无法同时满足 Reynolds 相似，模型尺度的粘性流场与实船有系统性差异：

- **舵效**：模型尺度下舵处伴流更大 → 舵效降低；但模型桨负荷更高、滑流速度更大 → 又增大舵效，两者部分抵消但不完全 [23]。
- **斜航分离阻力依赖 Re 数**，模型尺度 Re 更低、分离更强 [23]。
- Gao & Zhou（2018）用 URANS 系统对比 KVLCC2 模型尺度（$Re \approx 5\times10^{6}$）与实船尺度（$Re \approx 5\times10^{9}$）的操纵性水动力系数与艉部流场结构，证实尺度效应对导数有可观影响，该文被 ITTC 操纵委员会列为推荐工作 [15]。
- 数值研究进一步表明，船-桨-舵相互作用力与裸船体力一样是尺度效应的显著来源 [18]。

### 2.2 修正方法

- **舵效修正（Rudder Effectiveness Correction, REC/RSC）**：Ueno 等提出在自航模上加辅助推进器，使模型舵法向力与实船相似，从而改善模型-实船操纵运动相似性；后续扩展为"舵效与速度修正"（RSC），并计入主机扭矩限制（OLE）以估算实船操纵运动 [7][27]。
- **ITTC 规程层面**：自由自航试验规程要求加激流丝/砂带促进转捩，并承认自航点差异与桨-舵干扰是两大尺度效应来源 [9]。
- **数据驱动修正**：以 MMG（模型尺度导数）为骨架、用实船试航数据微调参数（见 1.3 节 CMA-ES 方法 [19]），本质上把尺度效应吸收进参数修正量。

---

## 3. 模型结构改进

### 3.1 MMG 基准结构

MMG（Ogawa-Kijima 等，1977 提出；Yasukawa & Yoshimura 2015 给出"MMG 标准方法"）将船体、桨、舵分开建模再叠加：

$$
X = X_H + X_P + X_R, \qquad Y = Y_H + Y_P + Y_R, \qquad N = N_H + N_P + N_R
$$

其相对 Abkowitz 整船 Taylor 展开模型的核心优势：**每个导数有明确物理意义**，且显式包含船-桨、船-舵干扰系数（$t_R, a_H, x_H, \gamma_R$ 等）[4][14][20]。

### 3.2 4-DOF 横摇耦合扩展

- **动机**：标准 3-DOF MMG 不适用于高重心、快速船（集装箱船、渡船）——横摇与回转耦合（steer-roll coupling）会显著改变回转特性 [13]。
- **方法**：在 3D-MMG 上加横摇运动方程，横摇力矩近似为船体侧向力乘垂向力作用点；水动力对横倾角 $\phi$ 的导数由不同横倾角下的斜航/旋臂试验或 CFD 获取 [13]。Yasukawa 等据此推导了简化的航向稳定性判据与稳态回转指数公式，结论是**横倾角增大使航向稳定性变差** [13]。
- **验证**：KCS 不同航速下的 4-DOF MMG 仿真验证表明该方法可复现带横摇的操纵响应 [13]；双桨渡船 4-DOF MMG 研究系统比较了 EFD-PMM 与 CFD-PMM 导数对建模精度的影响 [28]。
- **SIMMAN 结论呼应**：SIMMAN 2008 总结中明确指出"对低 GM 船舶必须计入第 4 自由度（横摇）" [14]。

### 3.3 大漂角非线性项

- 标准 MMG 船体横向力用大漂角非线性项表示，例如 $Y_H = \frac{1}{2}\rho L d U^2 (Y'_\beta \beta + Y'_r r' + Y'_{\beta\beta\beta}\beta^3 + Y'_{rrr}r'^3 + \cdots)$，其中横流阻力（cross-flow drag）项主导大漂角工况 [20]。
- 前进速度对导数的影响：Zhang 等（2019）试验/数值研究表明 $X_{vv}, Y_v, N_v$ 等导数随航速变化明显，低速工况必须单独获取导数，否则误差增大 [4]——与 Liu 等"导数需按目标 Fr 提取"的 CFD 结论一致 [1]。

### 3.4 浅水与岸壁效应

- 浅水使水动力导数显著增大：Yoshimura 的浅水公式与 Kijima-Nakiri 经验修正建立了横向导数对水深吃水比 $h/d$ 的依赖 [17]。典型现象：阻力增加、航速下降可达 30%（浅水）至 60%（运河）、回转半径增大、舵效变差、船体下沉（squat）[17]。
- 岸壁效应（bank effect）：岸侧吸力 + 岸推艏力矩，与船-岸间距、水深、航速强相关；低速自主船操纵仿真已将其纳入 MMG 框架 [17]。
- SIMMAN 2020 专设浅水算例（KCS，H/T=1.2 等），EFD 基准数据由 Flanders Hydraulics/Ghent 大学提供 [5][16]；CFD 研究表明斜底（false bottom）布置对浅水试验结果有显著影响 [16]。

### 3.5 风、浪、流扰动建模

- **风**：Fujiwara 等（1998）的回归公式估算风压力/力矩（基于风洞试验数据库），是 MMG 框架下最常用的风模型 [3]。
- **浪**：二阶定常波浪漂移力叠加到操纵方程上；波中操纵可用"静水导数 + 波浪修正"灰箱结构（DNN 学静水修正与漂移力）实现 [21]；SIMMAN 2020 主题即为"波浪中操纵" [6]。
- **流**：均匀定常流下以船对水速度替换船对地速度即可；非均匀流（剪切流、潮流）需扩展 [14]。

### 3.6 低速 / 倒车 / 靠泊工况

- 标准 MMG 在低速下失效：桨-舵滑流失效（舵效依赖滑流速度）、船体横流主导、推力器介入；靠泊操纵建模综述（Zhang 等 2023，JMSE，被引 40+）指出 MMG 在靠泊场景存在"两个悬而未决的问题"（低速水动力与桨倒车特性）[20]。
- 对策：Kose 等的低速操纵数学模型、Yoshimura 等的"海洋与港内操纵统一数学模型"（2009）扩展 MMG 至低速域 [19]；Wakita 等用 RNN + 自由航行模型试验辨识低速操纵模型，并发现**随机操纵试验数据比标准回转/Z 形数据更适合训练泛化能力** [3][12]。

### 3.7 Abkowitz 整船模型对比

| 维度 | MMG（模块化） | Abkowitz（整船 Taylor 展开） |
|---|---|---|
| 结构 | 船体/桨/舵分别建模叠加 | 对合力做三阶 Taylor 展开 [14] |
| 导数意义 | 每个系数物理意义明确 [4][14] | 系数为纯数学拟合参数 |
| 干扰建模 | 显式含船-桨-舵干扰系数 | 干扰隐含在高阶项中 |
| 低速/倒车适用性 | 可通过换模块扩展（港内优先选 MMG）[14] | 大漂角/倒车下 Taylor 截断误差大 |
| 参数获取 | 可由经验公式（Kijima 等）+ 少量试验获得 | 通常需完整 PMM 或辨识 |
| 典型用途 | 操纵模拟器、设计阶段预报、控制设计 | 系统辨识基准、学术分析 |

---

## 4. 物理-数据混合建模（grey-box）

### 4.1 总体思路与代表路线

混合模型 = 物理骨架（MMG/Abkowitz/Nomoto）+ 数据驱动补偿器，兼顾可解释性与非线性表达力，且数据需求低于纯黑箱 [3]。主要路线：

| 路线 | 骨架 | 补偿器 | 代表工作与定量结论 |
|---|---|---|---|
| 加速度级残差补偿 | MMG/参考模型（RM） | SVM / LS-SVM / 随机森林 | Shi 等 RM-SVM/RM-RF：比纯物理模型精度高、数据需求低于纯数据驱动 [3]；Mei 等 grey-box（加速度为 I/O）[11] |
| 参数级辨识 | 4-DOF MMG | LS-SVM 辨识灰箱参数 | Chen 等（2022, Ocean Eng.）：三档噪声下 RMSE/MAPE 验证鲁棒性 [12] |
| 力/力矩级补偿 + 输出约束 | MMG | FNN + 20% 输出限幅 + kNN OOD 检测 | Hatayama 等（2026, JMST）：**预测精度较纯 MMG 平均提升约 30–50%**；20% 阈值取自 MMG 结构性残差量级（回转指标误差 2–6%、Z 形超越角误差约 20%）[3] |
| 高斯过程残差 | MMG | GP 回归残差 | Milgram（2026, FIT 学位论文）：MMG-GP 残差混合模型，面向海事自主化 [29] |
| 轨迹级误差修正 | 物理模型 | LSTM/ANN 序贯修正 | Skulstad 等：30 s 预报平均位置误差降低 4 m；Wang 等 2022：位置误差降低 90%（但结构黑箱化）[3] |
| 物理信息神经网络 | Nomoto（参数化主干） | LSTM 非参数残差 | 清华学报 2026：PINN 结构，Nomoto 预测 + LSTM 残差 [30] |
| 波浪工况灰箱 | 波中操纵方程 | DNN 学静水修正 + 二阶漂移力 | 《中国舰船研究》类期刊 2025 规则波灰箱建模 [21] |

### 4.2 关键设计经验（可引用）

1. **补偿位置选力/力矩级优于轨迹级**：保持 MMG 结构完整、可做力分解与因果分析，避免"再黑箱化" [3]。
2. **给数据驱动分量加物理界**：Hatayama 用 MMG 已知误差量级（20%）作为 FNN 输出约束，使 NN 只补偿结构性误差而非拟合噪声；并配 kNN 距离 OOD 检测，超出训练分布时抑制 NN 输出 [3]。
3. **训练数据设计**：随机操纵（含倒车、桨反转）数据比标准回转/Z 形试验更能覆盖状态空间；多步损失（T=5）可使观测噪声贡献以 $1/T$ 衰减 [3]。
4. **数据量参考**：Hatayama 试验仅 2330 / 4338 个样本即完成训练（70/30 划分）[3]——混合建模的"小数据"特性对工程应用关键。

### 4.3 稀疏辨识（SINDy）与方程发现

- SINDy（Brunton 等 2016, PNAS）从候选函数库 $\Theta(\mathbf{x})$ 中用稀疏回归选出最少项，直接发现白箱动力学方程 $\dot{\mathbf{x}} = \Theta(\mathbf{x})\Xi$ [31][32]。
- 在船舶操纵中的应用：Alexandersson（2025 博士论文综述）报道已有工作（2024）用 SINDy 削减操纵模型参数数量 [33]；"水动力字典库引导的自适应回归"将 SINDy 思想用于海事船舶动力学辨识 [32]。
- 定位：SINDy 输出仍是显式公式，可解释性与 MMG 相当，适合用于**发现 MMG 缺失的非线性项结构**（如低速耦合项），再回馈到模型结构改进（第 3 节）。

---

## 5. 验证与不确定性量化（V&V / UQ）

### 5.1 SIMMAN 研讨会：行业基准验证规程

- **目的**：通过与拖曳水池基准数据对比，对各种操纵预报方法（系统级/CFD 级）做盲测（blind benchmark）。标准船型：KVLCC2（油船）、KCS（集装箱船）、ONRT（水面战斗舰）。SIMMAN 2008/2014 聚焦深水与浅水操纵，SIMMAN 2020（实际 2023 年召开）主题为波浪中操纵 [6]。
- **评估指标演进**：SIMMAN 2014 起同时统计各提交结果的散布（标准差 $\sigma$）与误差（相对基准数据 D 的 % 误差），以绝对值误差均值 E 与标准差评估预报能力 [34]。
- **定量结论（ITTC 第 30 届大会报告，KVLCC2）**：

| 指标 | SIMMAN 2014 | SIMMAN 2020 |
|---|---|---|
| Z 形试验平均误差 | 27% | 16% |
| 回转试验平均误差 | 6% | 7% |
| 综合平均误差 | 16% | 11% |

  即 2014→2020 六年间 Z 形预报误差下降约 40%，回转误差基本持平，行业整体精度在提升但瞬态响应（Z 形）仍是主要短板 [34]。

- **SIMMAN 2008 经验性结论**（Stern 等 2011, JSR）：① 用自家模型试验数据+自有流程的"homegrown"方法结果更好；② 试验工况范围与数学模型必须一致，禁止外推；③ 低 GM 船必须含横摇第 4 自由度；④ 经验方法用得好也能给出不错预报 [14]。

### 5.2 ITTC 不确定度规程 7.5-02-06-04

针对"基于拘束操纵试验的操纵预报不确定度分析"，规程给出完整链条 [8]：

1. **源项分解**：模型特性、PMM 几何/控制、测量精度、水池环境、数据采集（AD/滤波/采样）、后处理（Fourier 阶次、拟合）六大类；
2. **灵敏度系数解析求导**：$U_R^2 = \sum_x \theta_x^2 U_x^2$，$\theta_x = \partial R/\partial x$；
3. **Monte Carlo 传播**：在测力不确定度（标准差）边界内按概率分布（PDF）生成多组水动力导数组合（多次拟合），对每组做回转/Z 形仿真，得到战术直径、超越角等关键指标的概率分布——即"力测量 PDF → 导数 PDF → 操纵指标 PDF"的传播链（Woodward 2013/2014 方法）[8]；
4. 附录 F 给出 KCS 浅水算例的完整 Monte Carlo 演示 [8]。

### 5.3 蒙特卡洛敏感性分析

- ITTC 操纵委员会报道：Shenoi 等（2015）对 S175 集装箱船把各水动力导数在均值 ±10%～±60% 范围内扰动，计算敏感度指数，识别出对操纵预报最关键的导数 [35]。
- 中文研究印证：孙寒冰等对 DTMB5415 的敏感度分析发现**线性导数对操纵运动影响大、非线性导数影响小**，为"经验公式粗估非线性导数 + 重点精算线性导数"的快速预报方案提供依据 [25]。
- 工程价值：敏感性排序决定"哪些导数值得花 PMM/CFD 成本精测，哪些可用经验公式"——直接指导 1.5 节四类途径的选型 [25][35]。

### 5.4 交叉验证与模型选择

- Alexandersson 等（2022, Ocean Eng.，被引 40+）提出完整辨识框架：逆动力学回归 + EKF + RTS 平滑降噪，用**交叉验证在一组竞争模型结构中选最优**；wPCC 与 KVLCC2 两案例表明，只用 Z 形试验数据训练即可准确预报回转圈 [10]。
- 要点：① 训练/验证工况分离（用 Z 形训练、回转验证，避免自洽假象）；② 处理多重共线性；③ 半经验公式作为先验 [10]。这套流程可直接移植到 MMG 导数辨识的验收环节。

---

## 6. 对本项目的启示（衔接 MMG 仿真可视化与精度优化）

1. **数据层**：CFD 虚拟拘束试验是性价比最高的导数来源（线性导数误差 <10%），且导数必须按目标 Fr/航速提取 [1][25]；实船/营运数据适合做参数微调而非从零辨识 [19][21]。
2. **结构层**：优先补足的 MMG 结构短板依次为——低速/倒车工况（横流+滑流失效）、4-DOF 横摇耦合（低 GM 船）、浅水/岸壁修正（Kijima/Yoshimura 型 $h/d$ 修正）[13][17][20]。
3. **混合层**：MMG 骨架 + 力/力矩级 NN 残差 + 物理输出约束 + OOD 检测是当前最稳妥的精度提升路线，报告平均精度提升 30–50%，且只需千级样本 [3][29]。
4. **验证层**：采用 SIMMAN 式盲测基准（回转+Z 形指标 % 误差）+ ITTC 7.5-02-06-04 的 Monte Carlo 不确定性传播 + 交叉验证选模型结构，构成完整 V&V 闭环 [6][8][10]。

---

## 参考来源

1. Liu J, et al. *Virtual PMM captive tests using OpenFOAM to estimate hydrodynamic derivatives and vessel maneuverability*. Ocean Engineering, 2023. https://www.sciencedirect.com/science/article/abs/pii/S0029801823020383
2. Du P, et al. *Ship maneuvering prediction based on virtual captive model test and system dynamics approaches*. Springer, 2022. https://link.springer.com/article/10.1007/s42241-022-0029-0
3. Hatayama K, et al. *Proposing a hybrid ship maneuvering model through force/moment-level integration of MMG and FNN with output constraints*. Journal of Marine Science and Technology, 2026. https://link.springer.com/article/10.1007/s00773-026-01115-0
4. Zhang C, et al. *Experimental and numerical investigations of advancing speed effects on hydrodynamic derivatives in MMG model, part I: Xvv, Yv, Nv*. Ocean Engineering, 2019. https://www.sciencedirect.com/science/article/abs/pii/S0029801819301143
5. SIMMAN 2020 Workshop 官网. https://www.simman2020.kr/
6. MARIN. *SIMMAN2020 — Workshop on Verification and Validation of Ship Manoeuvring Simulation Methods*. https://www.marin.nl/en/events/simman2020
7. Ueno M, Tsukada Y. *Estimation of full-scale ship manoeuvring motions from free-running model test with consideration of the operational limit of an engine (RSC 方法)*. Ocean Engineering, 2019. https://www.sciencedirect.com/science/article/abs/pii/S0029801818316081
8. ITTC Recommended Procedure 7.5-02-06-04. *Uncertainty Analysis for Manoeuvring Predictions based on Captive Manoeuvring Tests*. https://www.ittc.info/media/9687/75-02-06-04.pdf
9. ITTC Recommended Procedure 7.5-02-06-01. *Free Running Model Tests*. https://www.ittc.info/media/11864/75-02-06-01.pdf
10. Alexandersson M, et al. *System identification of Vessel Manoeuvring Models*. Ocean Engineering, 2022. https://www.sciencedirect.com/science/article/pii/S0029801822022235
11. Xu H, et al. *Review of System Identification for Manoeuvring Modelling*. 2025. https://d-nb.info/1365401103/34
12. Chen L, et al. *Grey-box identification modeling of ship maneuvering motion based on LS-SVM*. Ocean Engineering, 2022. https://doi.org/10.1016/j.oceaneng.2022.112957 （摘要见 https://trid.trb.org/View/2053131）
13. Yasukawa H, et al. *Practical maneuvering simulation method of ships considering the roll-coupling effect*. Journal of Marine Science and Technology, 2019. https://link.springer.com/article/10.1007/s00773-019-00625-4
14. SIMMAN 2008 验证与基准结论汇编（Stern et al. 2011, JSR 55(2):135–147 等）. https://1library.net/article/validation-of-simulations-amp-benchmark-data-simman.yekgjv1y
15. Gao Q, Zhou L. *URANS study of scale effects on hydrodynamic manoeuvring coefficients of KVLCC2*. Ocean Engineering, 2018. https://www.sciencedirect.com/science/article/pii/S0029801816300130
16. *False bottoms revisited: computational study for KCS under pure yaw motion in shallow water (H/T = 1.2)*. Journal of Marine Science and Technology, 2022. https://link.springer.com/content/pdf/10.1007/s00773-022-00912-7.pdf
17. Zhang S, et al. *State-of-the-Art Review and Future Perspectives on Maneuvering Modeling for Automatic Ship Berthing*. JMSE, 2023. https://www.mdpi.com/2077-1312/11/9/1824
18. 日本造船学会文献（模型-实船尺度效应与船-桨-舵相互作用比较研究）. https://dl.ndl.go.jp/view/prepareDownload?itemId=info:ndljp/pid/10577378&contentNo=1
19. Suyama R, et al. *Parameter fine-tuning method for MMG model using real-scale ship maneuvering data*. arXiv:2312.04224, 2023. https://arxiv.org/abs/2312.04224
20. MDPI JMSE 综述及 MMG/Abkowitz 对比资料（含低速/港内操纵统一模型文献）. https://www.mdpi.com/2077-1312/11/9/1824 ；MMG 与 Abkowitz 结构对比 https://www.mansim.org/include/downloads/paper_2.pdf
21. 中文灰箱建模研究：基于单参数自调节 RM-GO-LSVR 的船舶操纵灰箱辨识建模（长安大学学报）. http://jygc.chd.edu.cn/Upload/PaperUpLoad/4a498388-5064-458a-b5ae-59255891f1b5.pdf ；规则波中船舶操纵运动预报的灰箱建模研究. https://www.opticsjournal.net/Articles/OJ36447672ac53f6a3/FullText
22. MARIN. *Model experiment methods to assess manoeuvring in design stage*（HPMM/旋臂拘束试验方法）. https://www.marin.nl/api/marin/downloads/get-download/7425/6/2904/block_files_2z5gylo48hhog/eLJ5BBNYmGDN3nkf73M_47gL_U4=/Model experiment methods to assess manoeuvring in design stage.pdf
23. Schoop-Zipfel J. *Efficient Simulation of Ship Maneuvers in Waves*（博士论文，尺度效应分析）. TUHH. https://tore.tuhh.de/bitstream/11420/1378/1/Dissertation Schoop-Zipfel.pdf
24. 船舶操纵运动 CFD 数值模拟研究进展（综述，上海交大）. https://dcwan.sjtu.edu.cn/userfiles/船舶操纵运动CFD数值模拟研究进展(1).pdf
25. 孙寒冰等. 船舶操纵水动力导数的数值求解及敏感度分析. 中国舰船研究, 2022. https://www.ship-research.com/article/cstr/32390.14.j.issn.1673-3185.02243
26. ITTC Recommended Procedure 7.5-04-02-01. *Full Scale Manoeuvring Trials*. https://www.ittc.info/media/11976/75-04-02-01.pdf
27. Ueno M, Tsukada Y. *Rudder effectiveness correction for scale model ship testing*. Ocean Engineering, 2014. https://www.sciencedirect.com/science/article/abs/pii/S0029801814003916
28. *Development of a full 4-DoF MMG manoeuvring model for a twin-screw ferry under different heel conditions*. TRID. https://trid.trb.org/View/2782450
29. Milgram A R. *Residual Hybrid Approach to Ship Maneuvering and Power Prediction: MMG Model Corrected via Gaussian Process Regression*. Florida Tech 学位论文, 2026. https://repository.fit.edu/etd/1630/
30. 基于物理信息深度神经网络的船舶操纵运动响应模型系统辨识（Nomoto 主干 + LSTM 残差）. 清华大学学报（自然科学版）. https://www.sciopen.com/local/article_pdf/10.16511/j.cnki.qhdxxb.2026.27.044.pdf
31. Brunton S, Proctor J, Kutz J. *Discovering governing equations from data by sparse identification of nonlinear dynamical systems*. PNAS, 2016. https://robotics.caltech.edu/wiki/images/a/a3/BPK_PNAS.pdf
32. *Physics-informed identification of marine vehicle dynamics using hydrodynamic dictionary library-inspired adaptive regression*. https://www.researchgate.net/publication/378267306_Physics-informed_identification_of_marine_vehicle_dynamics_using_hydrodynamic_dictionary_library-inspired_adaptive_regression
33. Alexandersson M. *System identification and prediction models in ship dynamics*. Chalmers 博士论文, 2025. https://research.chalmers.se/publication/545492/file/545492_Fulltext.pdf
34. ITTC 第 30 届大会论文集（SIMMAN2020 与 SIMMAN2014 误差对比）. https://ittc2024.org/wp-content/uploads/2024/09/ITTC-30th-Proceedings-Volume-1.pdf ；操纵委员会报告 https://ittc2024.org/wp-content/uploads/2024/08/Report-of-the-Manoeuvring-Committee.pdf
35. ITTC 第 28 届操纵委员会报告（Shenoi 等敏感性分析引述）. https://www.ittc.info/media/7801/6-manoeuvring-committee.pdf
