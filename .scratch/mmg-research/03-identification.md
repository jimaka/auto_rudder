# MMG 模型精度优化调研素材 03：参数辨识方法

> 调研日期：2026-10-22。范围：MMG/Abkowitz 等分离型与整体型操纵模型的水动力导数辨识，覆盖经典最小二乘系、状态估计（Kalman 滤波）系、机器学习系（LS-SVM/NN/PINN）、智能优化系（GA/PSO/DE/CMA-ES 等），以及激励设计与可辨识性问题。每条重要结论标注来源（见文末"参考来源"编号）。

---

## 1. 问题表述与总体框架

### 1.1 辨识对象

以 3 自由度 MMG 标准模型为例（Yasukawa & Yoshimura, 2015）[R1]：

$$
(m+m_x)\dot u-(m+m_y)vr-x_Gmr^2=X_H+X_P+X_R
$$
$$
(m+m_y)\dot v+(m+m_x)ur+x_Gm\dot r=Y_H+Y_R
$$
$$
(I_{zz}+J_{zz}+x_G^2m)\dot r+x_Gm(\dot v+ur)=N_H+N_R
$$

其中船体水动力 $X_H,Y_H,N_H$ 通常展开为运动状态 $(u,v,r)$ 的多项式（Inoue 型或 Abkowitz 型），各项系数即"水动力导数/操纵性系数"，是辨识的目标参数 $\boldsymbol\theta$。参数获取的传统四条途径为：约束模试验（PMM/CMT/旋臂）、经验公式、CFD 虚拟约束模试验、系统辨识（SI）；SI 直接从自航模自由操纵试验或实船试航的运动时间序列反推参数，成本低、无尺度效应，是"模型精度优化"中最贴近实船的途径（ITTC 2005；Suárez & Abdel-Maksoud, 2026）[R2][R3]。

### 1.2 辨识的两类数学提法

- **方程误差法（equation-error）**：将运动方程改写为关于 $\boldsymbol\theta$ 的线性回归 $\mathbf{y}=A(\mathbf{x})\,\boldsymbol\theta+\boldsymbol\varepsilon$，其中回归矩阵 $A$ 由测得的 $(u,v,r,\delta,\dot u,\dot v,\dot r)$ 等构成；加速度由差分或滤波微分获得。LS 及其变体、LS-SVM 参数化辨识均属此类 [R4][R5]。
- **输出误差法（output-error）**：以仿真输出与实测轨迹的偏差最小化为目标 $\min_{\boldsymbol\theta} J=\sum_k\lVert \mathbf z_k^{\rm sim}(\boldsymbol\theta)-\mathbf z_k^{\rm meas}\rVert^2$，无解析梯度时用 GA/PSO/DE/CMA-ES 等全局优化；Kalman 滤波系则把参数增广进状态向量在线递推 [R6][R7]。

### 1.3 方法谱系总览（基于 Xu, Hinostroza & Guedes Soares 2025 综述对 92 篇文献的统计）[R8]

| 方法族 | 代表文献（节选） | 数据基础 |
|---|---|---|
| 最大似然 MLE | Åström & Källström 1976 | 实船试航 |
| 批量/改进 LS | Abkowitz 1980；Sutulo & Guedes Soares 2014（LS 框架）；Kim et al. 2017；Costa et al. 2021；Miyauchi et al. 2022 | 试航/自航模 |
| EKF | Hwang 1980；Fossen et al. 1996；Yoon & Rhee 2003；Araki et al. 2012；Perera et al. 2015/2016；Jeon et al. 2022 | 试航/自航模/CFD |
| UKF/EnKF | Revestido & Velasco 2012；Subchan et al. 2019；Zheng et al. 2022；Koike et al. 2023 | 试航/自航模 |
| SVM 系 | Luo & Zou 2009（LS-SVM）；Zhang & Zou 2011（ε-SVR）；Luo et al. 2016（SVM+PSO）；Xu & Guedes Soares 2019/2020（截断 LS-SVM）；Hu et al. 2021 | 仿真/PMM/自航模/试航 |
| 神经网络 | Moreira & Guedes Soares 2003（RNN）；Rajesh & Bhattacharyya 2008；Wang et al. 2015；Jiang et al. 2022（LSTM）；Wakita et al. 2022 | 仿真/试航/自航模 |
| PINN | Xu et al. 2022；小池/日本船舶海洋工学会 2025（PINN+MMG） | 自航模/实测 |
| 全局优化 | Sutulo & Guedes Soares 2014（GA）；Bai et al. 2019（改进 GA）；Miyauchi et al. 2022（CMA-ES）；Xu & Guedes Soares 2020（量子进化） | 仿真/试航/自航模 |
| 高斯过程/贝叶斯 | Ariza Ramirez et al. 2018；Xue et al. 2020a/b；Ouyang & Zou 2021；MCMC（JMST 2024） | 仿真/自航模 |

---

## 2. 经典最小二乘系

### 2.1 批量最小二乘（Batch LS / OLS）

**核心思路**：将操纵方程写成线性回归 $\mathbf y=A\boldsymbol\theta+\boldsymbol\varepsilon$，最小二乘解 $\hat{\boldsymbol\theta}=(A^{\top}A)^{-1}A^{\top}\mathbf y$。这是 SI 辨识水动力导数的起点：Abkowitz（1980）在 SNAME 汇刊上系统建立了从操纵试验数据辨识水动力特性的方法 [R9]；Holzhüter（1990）提出面向自适应航迹控制的鲁棒 LS 辨识 [R5]。

**精度水平**：在干净仿真数据上，线性导数通常可恢复到与真值几乎一致；但有噪声/共线性时OLS 解不稳定（法方程病态），参数会出现量级很大但相互抵消的虚假值（cancellation，见 §6）[R3]。Zheng et al.（2022）在 KCS 自航模试验中对比显示，OLS 的轨迹与运动参数 RMSE 明显大于 KF/EKF/UKF，四者精度排序为 UKF > EKF > KF > OLS [R7]。

**局限**：对初值与噪声敏感、对共线性无防护、无法在线运行 [R5][R7]。

### 2.2 约束/正则化最小二乘（CLS、Ridge、截断 SVD、Lasso）

针对 $A^{\top}A$ 病态与参数漂移，主流做法是给 LS 加约束或罚项：

- **岭回归（Ridge / Tikhonov，即 $\ell_2$ 约束最小二乘）**：$\hat{\boldsymbol\theta}=(A^{\top}A+\lambda I)^{-1}A^{\top}\mathbf y$。Yoon & Rhee（2003）在"先估计后建模"（Estimation-Before-Modeling, EBM）框架下用岭回归从实船试航数据辨识操纵方程水动力系数，并通过修改输入工况抑制参数漂移 [R10]。Suárez & Abdel-Maksoud（2026）基于 KCS 的 URANS 自由操纵数据系统比较 OLS/Lasso/Ridge/SVR，结论是 **Ridge 在计算效率与预测精度间折中最好**；用辨识模型重构训练工况时 IMO 操纵指标的平均相对误差约 0–2.4% [R3]。
- **截断奇异值分解（TSVD）**：Xu & Guedes Soares（2019/2020）提出"最优截断 LS-SVM"，对病态核矩阵做截断 SVD，丢弃小奇异值方向，辨识浅水中 DTC 船模的非线性操纵模型系数，并给出参数不确定度/置信界 [R11]。
- **Lasso（$\ell_1$ 约束）**：宋利飞等（2025，《中国舰船研究》）在 MMG 简化分离型模型辨识中引入 Lasso 做系数筛选，缓解共线性与参数漂移 [R12]。
- **差分重构样本**：Luo & Li（2017）通过附加激励与差分方法降低输入矩阵多重共线性，显著减小（但无法根除）参数漂移 [R13]。

**核心结论**：CLS/正则化类方法是"以微小偏差换方差大幅收缩"，在共线性不可避免（试验工况有限）时是把 LS 拉回实用的关键 [R3][R10][R13]。

### 2.3 递推最小二乘（RLS）与遗忘因子

**核心思路**：在线逐样本更新
$$
K_k=\frac{P_{k-1}\phi_k}{\lambda+\phi_k^{\top}P_{k-1}\phi_k},\quad
\hat{\boldsymbol\theta}_k=\hat{\boldsymbol\theta}_{k-1}+K_k\bigl(y_k-\phi_k^{\top}\hat{\boldsymbol\theta}_{k-1}\bigr),\quad
P_k=\frac{1}{\lambda}\bigl(I-K_k\phi_k^{\top}\bigr)P_{k-1}
$$
遗忘因子 $\lambda\in(0,1]$（常取 0.95–0.999）使旧数据指数衰减，跟踪慢时变参数。

**代表工作与结论**：

- 贾欣乐、杨盐生《船舶运动数学模型——机理建模与辨识建模》（1999）系统整理了 RLS 等辨识建模方法，是国内该方向的奠基性教材 [R14]。
- Nguyen, Park & Ohtsu 用 RLS 在线辨识船舶自动驾驶控制系统参数并构成极点配置自校正控制 [R15]。
- Zhu et al.（2017b）将 RLS 与 SVM 结合辨识操纵模型参数 [R16]。
- Huang et al.（2026, Sci. Rep.）提出 FFRLS-MPC：带遗忘因子 RLS 在线辨识船舶航向保持响应模型参数，与 MPC 耦合应对时变船体动力与环境扰动 [R17]。
- 多新息（multi-innovation）推广：Zhang, Zhang & Pang（2015, ISA Trans.）用多新息自构造 LS 从**实船试航数据**辨识 4 自由度操纵模型；Zhao et al.（2022, JMSE）进一步提出非线性多新息算法辨识 3-DOF 模型 [R18][R19]；Nature Sci. Rep.（2024）提出基于辅助模型的非线性新息 LS，解决试验数据部分状态不可测问题 [R20]。

**局限**：$\lambda$ 过小导致协方差"爆胀"/估计抖动，过大则跟踪慢；同样受共线性影响；多用于低维响应模型（Nomoto 型）或经结构简化的参数集 [R17][R18]。

---

## 3. 状态估计类：EKF / UKF / EnKF

### 3.1 核心思路

将待估参数并入状态向量 $\tilde{\mathbf x}=[\mathbf x;\,\boldsymbol\theta]$，令 $\boldsymbol\theta_{k+1}=\boldsymbol\theta_k+\mathbf w_k$（随机游走），对非线性状态空间模型递推滤波。EKF 需对 MMG 方程求雅可比并局部线性化；UKF 用 $2n+1$ 个 sigma 点经无迹变换传播均值与协方差，避免线性化误差且无需雅可比 [R7][R21]。

### 3.2 代表工作与精度

| 文献 | 方法 | 模型/数据 | 关键结论 |
|---|---|---|---|
| Hwang 1980（MIT 博士论文） | EKF | 改进 Abkowitz；ESSO OSAKA 实船试航 | 首次系统展示 EKF 辨识操纵系数；提出"并行处理"抑制参数漂移 [R8][R22] |
| Fossen et al. 1996 | EKF | DP 船舶，试航 | 参数增广 EKF 辨识非线性操纵模型 [R8] |
| Yoon & Rhee 2003 | EBM+EKF+岭回归 | 实船试航 | 两步法（先估计力/矩，再回归系数），改善可辨识性 [R10] |
| Araki et al. 2012（IIHR） | EKF | 实验/系统生成/CFD 三种自由操纵数据 | 证明 EKF-SI 可取代大量约束模试验重建操纵系数；定量一致仍依赖数据质量 [R23] |
| Revestido & Velasco 2012 | UKF | 非线性操纵模型，试航 | UKF 免线性化，对模型不确定性比 EKF 更鲁棒 [R24] |
| Subchan et al. 2019 | UKF+RLS | 4-DOF，自航模 | UKF 先估计水动力/力矩，再由 RLS 回归导数 [R25] |
| Zheng et al. 2022 | UKF+滚动小波去噪 | KCS 1:75.5 自航模（±20° Z 形） | 在线辨识精度 UKF>EKF>KF>OLS；去噪后收敛更快更稳 [R7] |
| Koike et al. 2023 | UKF vs EnKF（MMG 低速靠泊模型） | 仿真+风干扰 | **建模误差对估计精度的影响远大于观测噪声**；UKF 对建模误差比 EnKF 稳健 [R21] |
| Jeon et al. 2022 | EKF | 4-DOF 军舰完整/破舱，自航模 | 辨识完整与破损状态的操纵模型 [R26] |
| KCS 波浪中辨识（IOP 2019） | 状态增广 EKF | URANS-CFD 生成旋回/Z 形数据 | 多工况并行处理改善收敛；同时估计波浪增阻 [R27] |

**数据需求**：连续采样的舵角、转速、航向/航迹、（最好含）横漂速度与转艏角速度；采样率显著影响精度——Xu, da Silva & Guedes Soares（2024）量化分析了实船试航采样率对水动力参数估计的影响 [R28]。

**典型误差量级**：以 Zheng 2022 为例，UKF 对 $u,v,r$ 的 RMSE 在四算法中最小（具体值随去噪与否变化，去噪后明显下降）[R7]；Araki 2012 表明用 CFD 自由操纵数据经 EKF 重建的系数可使系统仿真与实验趋势一致，但"定量一致"需高质量数据 [R23]。

**局限**：EKF 需推导雅可比、对初值与噪声协方差 $Q,R$ 整定敏感；UKF 免雅可比但参数维度高时 sigma 点数目与病态协方差成为负担；所有滤波法都强依赖模型结构正确性（Koike 2023）[R21]。

---

## 4. 机器学习类

### 4.1 LS-SVM（最小二乘支持向量机）及其变体

**核心思路**（Suykens & Vandewalle 1999）[R29]：把 SVM 的不等式约束改为等式约束并取平方损失，
$$
\min_{w,b,e}\ \tfrac12\lVert w\rVert^2+\tfrac{\gamma}{2}\textstyle\sum_i e_i^2,\quad {\rm s.t.}\ y_i=w^{\top}\varphi(x_i)+b+e_i
$$
经 KKT 条件化为线性方程组求解；取线性核时，回归系数即水动力导数，天然适合参数化辨识。

**代表工作与精度**：

- **Luo & Zou（2009, J. Ship Research）**：首次用 LS-SVM 辨识 Abkowitz 模型水动力系数（仿真 Z 形数据），重建系数与真值吻合良好，成为该方向被引最多的经典之一 [R30]。
- **Zhang & Zou（2011）**：ε-SVR 辨识 Abkowitz 模型 [R31]。**Wang, Zou & Guedes Soares（2019）**：ν-SVM [R32]。
- **Luo, Guedes Soares & Zou（2016, JOMAE）**：SVM+PSO 联合辨识，PSO 优化超参数 [R33]。
- **Sutulo & Guedes Soares 系列**：其辨识框架（含经典 LS-SVM/回归思想与噪声建模）是后续工作的基准之一；2014 年离线辨识算法用带 Hausdorff 度量的经典 GA，在加白噪声的仿真响应上验证 [R6]（亦见 Hu et al. 2021 的转述 [R5]）。
- **Xu & Guedes Soares（2019/2020）**：最优截断 LS-SVM 处理浅水 PMM 数据的病态核矩阵；量子进化算法选超参 [R11][R34]。
- **Hu et al.（2021, JMSE）**：LS-SVM+小波阈值去噪，KVLCC2（RANS 导数作真值）：**线性导数大多非常接近真值；高阶导数误差较大，但 20°/10°、15°/15° Z 形与 35° 旋回预测仍与参考吻合**；大舵角下高阶导数误差会累积放大 [R5]。
- **Xu, da Silva & Guedes Soares（2024）**：截断 LS-SVM 用于实船试航并量化采样率影响 [R28]。

**典型误差量级**：线性/加速度导数相对误差可达百分之几量级；高阶导数在含噪时误差显著（可超 50%），但宏观操纵指标误差仍小（训练工况 IMO 指标 MRAE≈0–2.4% 量级，见 [R3]）。

**局限**：解缺乏稀疏性（LS-SVM 固有）；核矩阵病态时参数漂移；超参数 $(\gamma,\sigma)$ 需外部优化 [R5][R11]。

### 4.2 神经网络（BP/RBF/RNN/LSTM）

- **Moreira & Guedes Soares（2003）**：递归神经网络（RNN）建立操纵动态隐式模型，基于 Mariner 仿真训练；2012 年扩展到双体船实船数据 [R35]。
- **Rajesh & Bhattacharyya（2008）**：ANN 对大型油轮非线性操纵做非参数辨识（试航数据）[R36]。
- **Zhang & Zou（2012/2013）**：Chebyshev 正交基前馈网络黑箱建模 [R37]。
- **Wang, Er & Han（2015, IEEE TCyb）**：广义椭球基函数模糊神经网络辨识大型油轮模型 [R38]。
- **Jiang et al.（2022）**：LSTM 深度网络辨识建模与预测 [R39]；**Hao et al.（2022）** RNN 非参数建模 [R40]；**Wakita et al.（2022）** NN 辨识低速 MMG 模型参数（靠泊场景）[R41]。

**精度/局限**：对训练工况内预测精度高（轨迹误差常可压到几个百分点）；但属黑箱/灰箱，外推性差、易过拟合、不可解释，参数不直接对应物理导数（隐式模型）[R35][R39]。

### 4.3 物理信息神经网络（PINN）与深度混合

**核心思路**：损失函数叠加物理方程残差
$$
\mathcal L=\mathcal L_{\rm data}+\lambda\,\mathcal L_{\rm physics},\qquad
\mathcal L_{\rm physics}=\bigl\lVert \mathcal F(\dot{\mathbf x},\mathbf x,\delta;\boldsymbol\theta)\bigr\rVert^2
$$
MMG/操纵方程作为软约束嵌入训练，可用少量样本同时辨识物理参数。

- **Xu P.F. et al.（2022, JMSE，被引 ~90）**：首次将 PINN 用于 USV 动力学辨识，青淮河 Z 形+直线试验数据，验证小样本下参数辨识与预测 [R42]。
- **日本船舶海洋工学会讲演会（2025）**：将 MMG 方程嵌入前馈网络构成 PINN，辨识操纵模型 [R43]。
- **《中国舰船研究》（2026）**：改进 PINN 辨识船舶响应模型参数，报告高精度辨识与较好泛化 [R44]。
- **SSRN 预印本（2026）**：在线自适应物理引导神经网络，引用 Xu et al. 2022 的若干 Z 形工况小样本辨识 [R45]。

**局限**：训练成本高；损失权重 $\lambda$ 需调；强非凸，结果依赖初值与采样分布；参数置信度量化尚不成熟 [R42][R45]。

---

## 5. 智能优化类：GA / PSO / DE / CMA-ES 等

**核心思路**：输出误差框架下直接最小化轨迹/指标失配 $J(\boldsymbol\theta)$，无需回归结构、可处理不可微/强非线性目标，参数可加箱型约束。

| 算法 | 代表文献 | 数据 | 关键结论 |
|---|---|---|---|
| GA | Sutulo & Guedes Soares 2014（Ocean Eng.）[R6] | 自航模自由操纵（含噪仿真验证） | 经典 GA+Hausdorff 度量做离线辨识，奠定输出误差路线 |
| 改进 GA | Bai et al. 2019（FGCS）[R46] | 实船试航 | 改进 GA+局部加权学习辨识操纵模型 |
| GA 调参 | Miller 2021（Appl. Sci.）[R47] | 模型试验 | GA 整定 Nomoto 模型系数，31 次引用 |
| PSO | Luo et al. 2016（JOMAE）[R33] | KVLCC 自航模 | PSO 优化 SVM 超参数并辨识 Abkowitz 系数 |
| 改进 PSO/ACO | 戴运桃等（中文）[R48] | 仿真 | 改进 PSO/蚁群分别辨识横向/纵向水动力参数 |
| CMA-ES | Miyauchi et al. 2022（JMST/arXiv）[R49] | 自航模随机操纵+旋回+Z 形 | **探索 57 个 MMG 参数；辨识模型对自由操纵试验的吻合优于约束模试验(CMT)取参方案；仅需约 1 小时船模试验数据**（实船折算约 7 h） |
| 量子进化 QEA | Xu & Guedes Soares 2020 [R34] | 浅水自航模 | 与截断 LS-SVM 结合选超参 |
| ABC/CS/GWO/BAS 等 | Zhu et al. 2017a；Xu P. et al. 2020d；Zhang X. et al. 2022a；Chen C. et al. 2019 [R50] | 仿真/自航模 | 主要用于优化 SVM/GP 超参数或响应模型指数 |

**说明**：DE（差分进化）在船舶操纵水动力导数辨识中的直接应用相对少见，多作为通用全局优化器出现于 USV/AUV 建模与算法对比研究；其变异-交叉-选择机制与 GA/PSO 同族，工程结论可互相借鉴（识别类应用以 GA/PSO/CMA-ES 为先例）[R49][R51]。

**精度水平**：Miyauchi 2022 是标志性结果——CMA-ES 以随机操纵为主的训练集（目标函数含位置+速度分量的 $J_2$ 最佳）使靠泊、随机、旋回、Z 形全工况仿真优于 CMT 取参模型，说明"轨迹级拟合"可达很高精度 [R49]。

**局限**（来自 [R49] 的明确讨论）：同时估计多参数时出现"抵消效应"（cancellation effect），参数会漂移、单独物理意义丧失；船型修改后需整套数据重辨识（丧失 MMG 模块化优势）；计算量大（该例 10 万代/5 天，Xeon 工作站）。

---

## 6. 激励设计与可辨识性

### 6.1 持续激励（PE）与标准操纵工况

- 参数一致收敛要求回归量满足持续激励：存在 $\alpha>0$ 使 $\sum_{k}\phi_k\phi_k^{\top}\succeq\alpha I$ 在时间窗内成立。Chalmers（Alexandersson 2022 学位论文及后续）指出：**缓解多重共线性最有效的方法是获得激励更充分的数据**——输入信号频谱要足够丰富以激发所有模态 [R52]。
- 标准工况：IMO MSC.137(76) 的 10°/10°、20°/20° Z 形与 35° 旋回是试航基准，也是多数辨识研究的训练数据 [R3][R5]；但它们最初为操纵性验收而设计，**并非为辨识最优**——Suárez & Abdel-Maksoud 2026 表明大舵角 Z 形（如 35°/35°）用于辨识是合适的，前提是处理好共线性；多工况组合训练显著优于单工况 [R3][R53]。
- 富激励信号：PRBS（伪随机二进制）舵角激励（Zhao et al. 2022, Ocean Eng.）[R54]；随机操纵（Nonaka 1972 首倡；Miyauchi 2022 证明其高效）[R49]；Perera et al.（2016, IEEE JOE）设计持续激励操纵辨识含非结构不确定性的操船模型 [R55]。
- 实船约束：全尺寸船难以提供充分激励（操舵装置能力、安全限制），全参数估计困难（DTU 数字孪生研究）[R56]；Yue et al.（2022）提出无持续激励条件下的在线自适应辨识 [R57]；Li et al.（2023）优化模型结构以降低激励需求 [R58]。
- 试验优化设计：Sutulo & Guedes Soares（2002, J. Ship Research）提出操纵试验优化设计算法；Wang, Guedes Soares & Zou（2020, Ocean Eng. 196:106778）做非线性操纵模型激励信号优化设计 [R59][R60]。

### 6.2 共线性、参数漂移与抵消效应

- 机理：多项式/交叉项使回归矩阵列近线性相关，$A^{\top}A$ 病态 → LS 解方差爆炸、参数成对放大且互相抵消；训练工况拟合完美、换工况即失效（Suárez 2026 的力分解图直观展示）[R3]。
- 诊断：方差膨胀因子 ${\rm VIF}_j=1/(1-R_j^2)$（经验阈值 5–10）；条件数；缩减系数集（如 Mucha 2017 缩减集使 VIF 降低数个量级）[R3]。
- 经典论述：Hwang（1982）"cancellation effect and parameter identifiability of ship steering dynamics"（ISP 29(332)）[R61]；Luo（2016, Math. Probl. Eng.）系统讨论 SI 建模的参数可辨识性 [R62]；Luo & Li（2017）参数漂移抑制措施 [R13]。
- 工程对策汇总：①缩减/结构化参数集（敏感性分析筛选）[R3][R12][R63]；②正则化（Ridge/TSVD/Lasso）[R3][R10][R11]；③多工况/富激励数据 [R3][R49]；④EBM 两步法 [R10]；⑤差分重构样本 [R13]。

### 6.3 敏感性与置信区间

- 局部敏感性：孙寒冰等（2022，《中国舰船研究》）对水动力导数做 ±100% 摄动分析其对操纵运动参数的敏感度 [R63]；Shenoi et al.（2015）基于敏感性简化模型 [R5]。
- 全局敏感性：Gavrilin & Steen（2018, Appl. Ocean Res.）对客滚船模块化操纵模型做全局敏感性分析+重复辨识 [R64]；Pires da Silva et al.（2023, JMSE）操纵模型敏感性分析 [R65]。
- 不确定性量化：LS 框架下 $\mathrm{cov}(\hat{\boldsymbol\theta})\approx\hat\sigma^2(A^{\top}A)^{-1}$（Cramér–Rao 意义）；Xu et al.（2019a, Ocean Eng. 173）对 PMM 估计做不确定度分析 [R66]；截断 LS-SVM 给出参数不确定度与置信界 [R11]；MCMC 给出 MMG 水动力系数后验分布（JMST 2024，KCS 自航模）[R67]。
- 采样率影响：Xu, da Silva & Guedes Soares（2024, JMSE 12(3):407）量化实船试航采样率对参数估计的影响 [R28]。

### 6.4 试验设计要点（可直接写入报告）

1. 训练数据：优先"大角度 Z 形 + 旋回 + 随机/PRBS 操纵"组合，时长折算实船约数小时即可支撑灰箱辨识 [R3][R49]。
2. 训练/测试工况不重叠舵角，检验泛化 [R49]。
3. 预处理：无因次化（Prime System）、去趋势、小波阈值去噪可显著降低辨识误差 [R5][R7]。
4. 必须先做 VIF/敏感性筛查再定参数集，"大系数集≠更准" [R3]。
5. 辨识结果必须报告不确定度/置信区间（LS 协方差、MCMC 后验或重复辨识散布）[R66][R67][R64]。

---

## 7. 方法横向对比（报告主表）

| 方法族 | 代表文献 | 数据需求 | 典型精度（对试验/CFD 对标） | 主要局限 |
|---|---|---|---|---|
| 批量 LS | Abkowitz 1980 [R9]；Costa 2021 [R8] | 单/多工况时间序列，需加速度 | 干净数据下线性导数≈真值；含噪时不稳定 [R3][R7] | 病态、怕噪声、离线 |
| CLS/Ridge/TSVD | Yoon & Rhee 2003 [R10]；Xu & Guedes Soares 2019 [R11]；Suárez 2026 [R3] | 同上 | Ridge 为精度-效率最优折中；训练工况 IMO 指标 MRAE≈0–2.4% [R3] | 引入偏差；超参 $\lambda$ 需选 |
| RLS+遗忘因子/多新息 | Zhu 2017b [R16]；Huang 2026 [R17]；Zhang 2015 [R18] | 在线序列；多为响应模型 | 在线跟踪时变参数；精度随 $\lambda$ 折中 [R17] | 维数受限；共线性下漂移 |
| EKF | Hwang 1980 [R22]；Yoon & Rhee 2003 [R10]；Araki 2012 [R23] | 试航/自航模/CFD 自由操纵 | 可替代部分约束模试验；定量一致依赖数据质量 [R23] | 雅可比推导、初值/$Q,R$ 敏感 |
| UKF/EnKF | Revestido 2012 [R24]；Zheng 2022 [R7]；Koike 2023 [R21] | 同上 | UKF>EKF>KF>OLS（RMSE）[R7]；建模误差是主导误差源 [R21] | 高维负担；强依赖模型结构 |
| LS-SVM 系 | Luo & Zou 2009 [R30]；Hu 2021 [R5] | 仿真/PMM/自航模 | 线性导数误差百分之几；高阶导数含噪误差大但宏观预测仍好 [R5] | 解不稀疏；核病态；超参依赖 |
| NN/LSTM | Moreira 2003 [R35]；Jiang 2022 [R39] | 大量覆盖工况的数据 | 训练域内轨迹误差可至百分之几 | 黑箱、外推差、过拟合 |
| PINN | Xu P.F. 2022 [R42]；船研报 2026 [R44] | 小样本（若干 Z 形） | 小样本下参数辨识+预测兼优（定性）[R42] | 训练成本高；UQ 不成熟 |
| GA/PSO/CMA-ES | Sutulo 2014 [R6]；Miyauchi 2022 [R49] | 轨迹级数据（可含随机操纵） | CMA-ES 全工况优于 CMT 取参 [R49] | 计算量大；抵消效应致参数不可独立解释 |

---

## 8. 对本项目（MMG 仿真+Python 调参链）的启示

1. 仓库现有 RLS 调参工具链与文献主流一致：响应模型层用 RLS/遗忘因子在线化（[R16][R17]），水动力导数层用批量/正则化 LS 或 LS-SVM（[R3][R30]）。
2. 精度优化优先级建议：先做**共线性诊断（VIF）+ 参数集缩减**，再选辨识器——文献证据表明这比更换算法收益更大 [R3][R13]。
3. 激励设计：在仿真端生成"Z 形+旋回+PRBS/随机"组合数据集做训练与泛化验证分离 [R49][R54]。
4. 结果交付应含不确定度（LS 协方差近似或重复辨识散布），与 SIMMAN 基准（KCS/KVLCC2）对标；CFD 自由操纵基准的操纵指标误差量级约 10–20%（ overshoot 最大约 19%、旋回直径约 10%）可作为对标参照系 [R3]。

---

## 参考来源

- [R1] Yasukawa H, Yoshimura Y (2015). Introduction of MMG standard method for ship maneuvering predictions. J. Mar. Sci. Technol. 20:37-52. https://doi.org/10.1007/s00773-014-0293-y （转引自 https://www.preprints.org/manuscript/202406.2049 ）
- [R2] ITTC (2005). Final report and recommendations to the 24th ITTC（操纵性委员会报告，四种参数获取途径）. 转引自 Xu et al. 2025 综述.
- [R3] Suárez RF, Abdel-Maksoud M (2026). Regularized Machine Learning for System Identification of Ship Free-Running Manoeuvres from CFD-Based Synthetic Data: A Comparative Study. arXiv:2606.17121. https://arxiv.org/html/2606.17121v1
- [R4] Hu Y et al. (2021). Identification of Ship Hydrodynamic Derivatives Based on LS-SVM with Wavelet Threshold Denoising. JMSE 9(12):1356. https://www.mdpi.com/2077-1312/9/12/1356
- [R5] 同 [R4]（方程误差回归结构、Holzhüter 1990 鲁棒 LS、参数漂移讨论）.
- [R6] Sutulo S, Guedes Soares C (2014). An algorithm for offline identification of ship manoeuvring mathematical models from free-running tests. Ocean Eng. 79:10-25. https://doi.org/10.1016/j.oceaneng.2014.01.007
- [R7] Zheng J et al. (2022). An Unscented Kalman Filter Online Identification Approach for a Nonlinear Ship Motion Model Using a Self-Navigation Test. Machines 10(5):312. https://www.mdpi.com/2075-1702/10/5/312
- [R8] Xu H, Hinostroza MA, Guedes Soares C (2025). Review of System Identification for Manoeuvring Modelling of Marine Surface Ships. J. Mar. Sci. Appl. https://link.springer.com/article/10.1007/s11804-025-00681-w （HTML: https://html.rhhz.net/jmsa/html/20250301.htm ）
- [R9] Abkowitz MA (1980). Measurement of hydrodynamic characteristics from ship maneuvering trials by system identification. SNAME Trans. 88:283-318. https://trid.trb.org/View/157366
- [R10] Yoon HK, Rhee KP (2003). Identification of hydrodynamic coefficients in ship maneuvering equations of motion by Estimation-Before-Modeling technique. Ocean Eng. 30:2379-2404. https://doi.org/10.1016/S0029-8018(03)00106-9
- [R11] Xu H, Guedes Soares C (2019). Hydrodynamic coefficient estimation for ship manoeuvring in shallow water using an optimal truncated LS-SVM. Ocean Eng. 191:106488. https://doi.org/10.1016/j.oceaneng.2019.106488
- [R12] 宋利飞等 (2025). 基于SVR的船舶简化分离型模型水动力系数辨识研究. 中国舰船研究. https://www.ship-research.com/cn/article/doi/10.19693/j.issn.1673-3185.03832
- [R13] Luo W, Li X (2017). Measures to diminish the parameter drift in the modeling of ship manoeuvring using system identification. Appl. Ocean Res. 67:9-20. https://doi.org/10.1016/j.apor.2017.06.008
- [R14] 贾欣乐, 杨盐生 (1999). 船舶运动数学模型——机理建模与辨识建模. 大连海事大学出版社. （转引自 https://zghh.cinnet.cn/article/doi/10.3969/j.issn.1000-4653.2026.04.002 ）
- [R15] Nguyen DH, Park JS, Ohtsu K. Pole-assignment self-tuning control with RLS identification for ship autopilot. J-Stage. https://www.jstage.jst.go.jp/article/jin/99/0/99_KJ00004697023/_pdf
- [R16] Zhu M, Hahn A, Wen YQ, Bolles A (2017). Parameter identification of ship maneuvering models using recursive least square method based on support vector machines. TransNav 11:23-29. https://doi.org/10.12716/1001.11.01.01
- [R17] Huang Y et al. (2026). FFRLS-MPC: An adaptive model predictive control method for robust ship course keeping. Sci. Rep. https://pubmed.ncbi.nlm.nih.gov/42260025/
- [R18] Zhang G, Zhang X, Pang H (2015). Multi-innovation auto-constructed least squares identification for 4 DOF ship manoeuvring modelling with full-scale trial data. ISA Trans. 58:186-195. https://doi.org/10.1016/j.isatra.2015.04.004
- [R19] Zhao B, Zhang X, Liang C (2022). A novel parameter identification algorithm for 3-DOF ship maneuvering modelling using nonlinear multi-innovation. JMSE 10:581. https://doi.org/10.3390/jmse10050581
- [R20] (2024). Nonlinear innovation least squares with auxiliary model for ship motion identification. Sci. Rep. https://www.nature.com/articles/s41598-024-73081-9.pdf
- [R21] Koike H et al. (2023). A study on the implementation of nonlinear Kalman filter applying MMG model. J. Mar. Sci. Technol. https://link.springer.com/article/10.1007/s00773-023-00953-6
- [R22] Hwang WY (1980). Application of system identification to ship maneuvering. PhD thesis, MIT. （转引自 [R8]）
- [R23] Araki M et al. (2012). Estimating maneuvering coefficients using system identification methods with experimental, system-based, and CFD free-running trial data. Ocean Eng. 51:63-84. https://www.sciencedirect.com/science/article/pii/S002980181200162X
- [R24] Revestido Herrero E, Velasco González FJ (2012). Two-step identification of non-linear manoeuvring models of marine vessels. Ocean Eng. 53:72-82. https://www.sciencedirect.com/science/article/pii/S0029801812002429
- [R25] Subchan et al. (2019). Estimation of Hydrodynamic Coefficients using Unscented Kalman Filter and Recursive Least Square. https://scholar.its.ac.id/en/publications/estimation-of-hydrodynamic-coefficients-using-unscented-kalman-fi/
- [R26] Jeon M et al. (2022). Identification of 4-DoF maneuvering mathematical models for a combatant in intact and damaged conditions. IJNAOE 14:100480. https://doi.org/10.1016/j.ijnaoe.2022.100480
- [R27] (2019). On estimating the hydrodynamic coefficients and environmental loads for a free-running vessel in waves. IOP Conf. Ser. https://iopscience.iop.org/article/10.1088/1742-6596/1357/1/012007/pdf
- [R28] Xu H, da Silva PP, Guedes Soares C (2024). Effect of Sampling Rate in Sea Trial Tests on the Estimation of Hydrodynamic Parameters for a Nonlinear Ship Manoeuvring Model. JMSE 12(3):407. https://www.mdpi.com/2077-1312/12/3/407
- [R29] Suykens JAK, Vandewalle J (1999). Least squares support vector machine classifiers. Neural Process. Lett. 9:293-300. （转引自 [R4]）
- [R30] Luo WL, Zou ZJ (2009). Parametric identification of ship maneuvering models by using support vector machines. J. Ship Res. 53:19-30. https://doi.org/10.5957/jsr.2009.53.1.19
- [R31] Zhang XG, Zou ZJ (2011). Identification of Abkowitz model for ship manoeuvring motion using ε-support vector regression. J. Hydrodyn. 23:353-360. https://doi.org/10.1016/S1001-6058(10)60123-0
- [R32] Wang Z, Zou ZJ, Guedes Soares C (2019). Identification of ship manoeuvring motion based on nu-support vector machine. Ocean Eng. 183:270-281. https://www.sciencedirect.com/science/article/pii/S0029801819302112
- [R33] Luo W, Guedes Soares C, Zou Z (2016). Parameter identification of ship maneuvering model based on support vector machines and particle swarm optimization. J. Offshore Mech. Arct. Eng. 138:031101. https://doi.org/10.1115/1.4032892
- [R34] Xu H, Guedes Soares C (2020). Manoeuvring modelling of a containership in shallow water based on optimal truncated nonlinear kernel-based LS-SVM and quantum-inspired evolutionary algorithm. Ocean Eng. 195:106676. https://www.sciencedirect.com/science/article/pii/S0029801819307942
- [R35] Moreira L, Guedes Soares C (2003). Dynamic model of manoeuvrability using recursive neural networks. Ocean Eng. 30:1669-1697. https://doi.org/10.1016/S0029-8018(02)00147-6
- [R36] Rajesh G, Bhattacharyya SK (2008). System identification for nonlinear maneuvering of large tankers using artificial neural network. Appl. Ocean Res. 30:256-263. https://doi.org/10.1016/j.apor.2008.10.003
- [R37] Zhang XG, Zou ZJ (2013). Black-box modeling of vessel manoeuvring motion based on feed-forward neural network with Chebyshev orthogonal basis function. J. Mar. Sci. Technol. 18:42-49. （转引自 [R7] 参考文献）
- [R38] Wang N, Er MJ, Han M (2015). Large tanker motion model identification using generalized ellipsoidal basis function-based fuzzy neural networks. IEEE Trans. Cybern. 45:2732-2743. https://doi.org/10.1109/TCYB.2014.2382679
- [R39] Jiang Y et al. (2022). Identification modeling and prediction of ship maneuvering motion based on LSTM deep neural network. J. Mar. Sci. Technol. 27:125-137. https://doi.org/10.1007/s00773-021-00819-9
- [R40] Hao L et al. (2022). Recurrent neural networks for nonparametric modeling of ship maneuvering motion. IJNAOE 14:100436. https://doi.org/10.1016/j.ijnaoe.2022.100436
- [R41] Wakita K et al. (2022). On neural network identification for low-speed ship maneuvering model. J. Mar. Sci. Technol. 27:772-785. https://arxiv.org/abs/2111.06120
- [R42] Xu PF et al. (2022). A Physics-Informed Neural Network for the Prediction of Unmanned Surface Vehicle Dynamics. JMSE 10(2):148. https://www.mdpi.com/2077-1312/10/2/148
- [R43] (2025). A Study on Identifying Ship Maneuvering Models Using a Physics-Informed Neural Network with the MMG Model. 日本船舶海洋工学会講演会. https://www.jstage.jst.go.jp/article/conf/40/0/40_353/_article/-char/en
- [R44] (2026). Parameter Identification of Ship Response Model Based on an Improved Physics-Informed Neural Network. 中国舰船研究. https://www.ship-research.com/en/article/id/53181a43-56f2-4c61-9e99-c1968e3b1cca
- [R45] (2026). Online Adaptive Physics-Guided Neural Network for Ship Maneuvering. SSRN. https://papers.ssrn.com/sol3/Delivery.cfm/64c5d315-955b-4e35-846b-5f0d6b111899-MECA.pdf?abstractid=7360262
- [R46] Bai W, Ren J, Li T (2019). Modified genetic optimization-based locally weighted learning identification modeling of ship maneuvering with full scale trial. Future Gener. Comput. Syst. 93:1036-1045. https://doi.org/10.1016/j.future.2018.04.021
- [R47] Miller A (2021). Ship Model Identification with Genetic Algorithm Tuning. Appl. Sci. 11(12):5504. https://www.mdpi.com/2076-3417/11/12/5504
- [R48] 基于最小二乘支持向量机的无人艇MMG模型参数辨识研究（综述部分：戴运桃改进 PSO/ACO、梁松矩心 PSO 等中文工作）. http://202.114.89.108/openfile?dbid=72&objid=52_51_51_56_50_50&flag=free
- [R49] Miyauchi Y, Maki A, Umeda N, Rachman DM, Akimoto Y (2022). System parameter exploration of ship maneuvering model for automatic docking/berthing using CMA-ES. J. Mar. Sci. Technol. 27:1065-1083. https://arxiv.org/html/2111.06124v1
- [R50] Zhu M et al. (2017). Identification-based simplified model of large container ships using SVM and artificial bee colony algorithm. Appl. Ocean Res. 68:249-261. https://doi.org/10.1016/j.apor.2017.09.006 ；Xu P et al. (2020) cuckoo search SVM, Ocean Eng. 197:106898；Zhang X et al. (2022) modified grey wolf SVR, JMST 27:576-588.
- [R51] Gong Y et al. (2022). Mutation operator self-adaptive differential evolution PSO for USV navigation. https://pmc.ncbi.nlm.nih.gov/articles/PMC9763569/
- [R52] Alexandersson M (2022). System identification of Vessel Manoeuvring Models. Chalmers 学位论文 / Ocean Eng. 266:112940. https://research.chalmers.se/publication/533328/file/533328_Fulltext.pdf
- [R53] (2024). System identification with standard manoeuvres discussion. IFAC-PapersOnLine. https://papers.etn-sas.eu/assets/uploads/files/0f20b-1-s2.0-s2405896324018147-main.pdf
- [R54] Zhao Y et al. (2022). Identification of hydrodynamic coefficients of a ship manoeuvring model based on PRBS input. Ocean Eng. 246:110640. https://doi.org/10.1016/j.oceaneng.2022.110640
- [R55] Perera LP, Oliveira P, Guedes Soares C (2016). System identification of vessel steering with unstructured uncertainties by persistent excitation maneuvers. IEEE J. Ocean. Eng. 41:515-528. https://doi.org/10.1109/JOE.2015.2460871
- [R56] (2022). Machine Learning Enhancement of Manoeuvring Prediction for Ship Digital Twin using Full-scale Recordings. Ocean Eng. https://backend.orbit.dtu.dk/ws/files/277788007/1_s2.0_S0029801822009453_main.pdf
- [R57] Yue J et al. (2022). Online adaptive parameter identification of an unmanned surface vehicle without persistency of excitation. Ocean Eng. 250:110232. https://doi.org/10.1016/j.oceaneng.2021.110232
- [R58] Li S et al. (2023). Ship maneuvering model optimization for improved identification with less excitation. Ocean Eng. 280:114540. https://doi.org/10.1016/j.oceaneng.2023.114540
- [R59] Sutulo S, Guedes Soares C (2002). An algorithm for optimized design of maneuvering experiments. J. Ship Res. 46(3):214-227. https://doi.org/10.5957/jsr.2002.46.3.214
- [R60] Wang Z, Guedes Soares C, Zou Z (2020). Optimal design of excitation signal for identification of nonlinear ship manoeuvring model. Ocean Eng. 196:106778. （转引自 [R49] 参考文献 [61]）
- [R61] Hwang WY (1982). Cancellation effect and parameter identifiability of ship steering dynamics. Int. Shipbuild. Prog. 29(332):90. （转引自 [R49] 参考文献 [62]）
- [R62] Luo W (2016). Parameter identifiability of ship manoeuvring modeling using system identification. Math. Probl. Eng. 2016:8909170. https://doi.org/10.1155/2016/8909170
- [R63] 孙寒冰等 (2022). 船舶操纵水动力导数的数值求解及敏感度分析. 中国舰船研究. https://www.ship-research.com/article/cstr/32390.14.j.issn.1673-3185.02243
- [R64] Gavrilin S, Steen S (2018). Global sensitivity analysis and repeated identification of a modular maneuvering model of a passenger ferry. Appl. Ocean Res. 74:1-10. https://doi.org/10.1016/j.apor.2018.02.014
- [R65] Pires da Silva P, Sutulo S, Guedes Soares C (2023). Sensitivity analysis of ship manoeuvring mathematical models. JMSE 11:416. https://doi.org/10.3390/jmse11020416
- [R66] Xu H, Hassani V, Guedes Soares C (2019). Uncertainty analysis of the hydrodynamic coefficients estimation of a nonlinear manoeuvring model based on PMM tests. Ocean Eng. 173:450-459. https://doi.org/10.1016/j.oceaneng.2018.12.075
- [R67] (2024). MMG 3DOF model identification with uncertainty of observation and hydrodynamic maneuvering coefficients using MCMC method. J. Mar. Sci. Technol. https://link.springer.com/article/10.1007/s00773-024-01013-3
