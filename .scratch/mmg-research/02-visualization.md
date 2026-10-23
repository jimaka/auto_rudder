# 方向 02：船舶操纵 / MMG 仿真可视化技术调研

> 用途：《船舶MMG模型仿真可视化与模型精度优化方案调研报告》素材。
> 覆盖五个子方向：时域数据可视化、三维视景仿真、Web 可视化与数字孪生、实时/人在环仿真、代表性 MMG 仿真平台与开源项目。
> 调研日期：2026-10-22。

---

## 1. 时域数据可视化

### 1.1 典型图表类型

MMG 操纵仿真的输出本质上是状态时间序列
$\boldsymbol{x}(t)=[u,\,v,\,r,\,\psi,\,x_0,\,y_0]^{\mathsf{T}}$（有时扩展舵角 $\delta$、螺旋桨转速 $n$ 等），可视化围绕这些量展开：

| 图表类型 | 绘制内容 | 典型用途 |
|---|---|---|
| 时序曲线 | $u(t),v(t),r(t),\psi(t),\delta(t),n(t)$ 多子图叠绘 | Z 形试验、旋回试验过程分析，参数辨识残差诊断 |
| 航迹图（俯视图） | $(x_0,y_0)$ 平面轨迹 + 船型轮廓沿航向 $\psi$ 摆放 | 旋回圈直径/进距/战术直径量取，IMO 标准对比 |
| 极坐标旋回图 | 不同舵角 $\delta$ 下旋回直径、定常回转率 $r$ 的极坐标/参数曲线族 | 回转性随舵角、吃水、航速的全局规律展示 |
| 相图（相平面图） | $(v,r)$ 或 $(\psi,r)$ 相轨迹 | 航向稳定性判别（直线稳定性、回滞环），非线性动力学分析 |
| 3D 轨迹/姿态图 | $(x_0,y_0,-z_0)$ 加横摇 $\phi$、纵摇 $\theta$ | 波浪中操纵（6DOF 耦合）结果展示 |

旋回试验的关键度量（进距 $A_d$、战术直径 $D_T$、定常旋回直径 $D_s$）通常直接标注在航迹图上；IMO MSC.137(76) 标准要求提交这类图作为预报依据。学术文献中常见做法是 MATLAB 脚本直接构造旋回圈图（如 [Kupraty 在 MATEC 会议给出的 MATLAB 航迹建模代码](https://www.matec-conferences.org/articles/matecconf/pdf/2021/08/matecconf_istsml2021_01015.pdf)），商业工具（如 Siemens Simcenter）也提供 CG 轨迹绘图模板（[Siemens 社区问答](https://community.sw.siemens.com/s/question/0D54O00008ABE5LSAX/how-can-i-plot-the-turning-circle-how-to-plot-the-cg-data-when-the-ship-is-rotating-for-ship-maneuvering-test-i-have-attached-a-picture-for-example)）。

### 1.2 主流技术栈

| 工具 | 技术栈 | 优点 | 缺点 | 适用场景 |
|---|---|---|---|---|
| MATLAB (plot/subplot/polarplot) | MATLAB 原生 + Simulink 示波器 | 与 MMG/Simulink 模型无缝；出版级矢量图；MSS 工具箱内置船舶绘图函数 | 商业授权；交互性弱；不便嵌入 Web | 论文出图、试验报告、参数辨识 |
| Matplotlib + NumPy | Python | 免费、生态最大；与 SciPy 优化/辨识流程同栈 | 静态图为主，交互动画（FuncAnimation）性能一般 | 离线批量出图、CI 自动化报告 |
| Plotly / Dash | Python → JS(React+D3) | 交互缩放/悬停/联动；Dash 可快速搭监控面板；生态最大 | 大数据量（>10⁵ 点）流畅度依赖 WebGL 模式（scattergl） | 交互式试验分析、仿真结果 dashboard |
| Bokeh / HoloViews / Panel | Python → JS，支持服务端流式推送 | 原生 server 推送适合实时刷新；与 Datashader 配合可承载亿级点 | 生态小于 Plotly；深度定制需写 JS 回调 | 实时刷新的监控界面、大数据量航迹 |
| PyQtGraph | Python/Qt | 微秒级刷新，纯桌面实时曲线性能最好 | 无 Web 能力 | 桌面端实时仿真监视（配合 C 内核 socket 输出） |
| Gnuplot / 专用后处理 | — | 轻量、可脚本化 | 交互与美观度有限 | 快速检查、嵌入式环境 |

对比结论（综合 [GeeksForGeeks 对比](https://www.geeksforgeeks.org/which-one-is-better-bokeh-or-plotly/)、[pauliacomi.com 对比](https://pauliacomi.com/2020/06/07/plotly-v-bokeh.html)、[Stack Overflow 实时动画讨论](https://stackoverflow.com/questions/63589249/plotly-dash-display-real-time-data-in-smooth-animation)）：
- **离线报告/论文**：MATLAB 或 Matplotlib 足够；
- **交互分析、结果评审**：Plotly/Dash 开发效率最高；
- **实时流式监视**：Bokeh Server 或 PyQtGraph 更稳。

### 1.3 对本项目的映射

本项目已有 `control/sim`（C 内核输出 CSV）+ `sim_results/*.png/gif/csv` 的离线链路，对应"Matplotlib 离线出图"档位；若升级为交互评审，可将 CSV 直接喂给 Dash 面板，时序曲线、航迹图、相图三类视图联动，无需改动 C 内核。

---

## 2. 三维视景仿真

### 2.1 技术路线分类

船舶操纵视景仿真（visual scene / out-of-window rendering）经历三代技术路线：

| 代际 | 代表平台 | 特征 |
|---|---|---|
| 专用实时渲染引擎（2000s–2010s） | MultiGen Creator + Vega / Vega Prime；OpenSceneGraph (OSG) | 建模（Creator/OpenFlight 格式）与驱动（Vega/OSG API）分离；C++ 开发；多通道投影拼接 |
| 游戏引擎（2015s– ） | Unity (HDRP)、Unreal Engine 5 | 物理引擎+PBR 渲染+资产商店；开发周期从"月"压缩到"周"；VR 即插即用 |
| Web 引擎（2018s– ） | Three.js、CesiumJS、Babylon.js | 浏览器零安装分发；与数字孪生/监控大屏融合（见第 3 节） |

### 2.2 代表工具与案例

**(1) Vega Prime / Creator（传统军工/航海仿真主流）**
- 中文文献大量案例：[Creator/Vega Prime 在船舶动力装置视景仿真系统中的应用（黄伟等, 2008）](https://www.semanticscholar.org/paper/Creator%EF%BC%8FVega-Prime%E5%9C%A8%E8%88%B9%E8%88%B6%E5%8A%A8%E5%8A%9B%E8%A3%85%E7%BD%AE%E8%A7%86%E6%99%AF%E4%BB%BF%E7%9C%9F%E7%B3%BB%E7%BB%9F%E4%B8%AD%E7%9A%84%E5%BA%94%E7%94%A8-%E9%BB%84%E4%BC%9F-%E6%88%B4%E4%BD%99%E8%89%AF/a3d24f7b1c88e4ed9027c97eebaec3a907f189e4)介绍了纹理贴图、LOD、碰撞检测与机舱漫游实现；[基于 Vega 的双通道船舶甲板重吊视景仿真系统](https://d.wanfangdata.com.cn/Periodical/jckxjs201205014)用 MultiGen-Creator 建模 + Vega API + VC++ 驱动。
- 上海海事大学综合船舶操纵模拟器：12 通道 360° 环幕投影，场景管理采用 **Vega Prime** 平台，支持昼夜/能见度/海浪/尾迹效果（[内河船舶操纵模拟器视景系统的建模与仿真](https://m.fx361.com/news/2018/0531/19231833.html)）。
- 优点：多通道视景、传感器仿真（Vega SensorVision 可模拟红外/雷达视景，见[船舶航行复杂周围环境图像三维仿真](https://html.rhhz.net/jckxjsgw/html/73710.htm)）；工程成熟。
- 缺点：软件陈旧（Presagis 生态收缩）、授权昂贵、开发门槛高，新项目较少选用。

**(2) OpenSceneGraph (OSG)（开源渲染引擎）**
- Kongsberg K-Sim Navigation 的第七代视景系统 **SeaView R5 即基于 OSG 三维图形引擎开发**，以 MultiGen Creator 建模（[同上中文综述](https://m.fx361.com/news/2018/0531/19231833.html)）。
- 国内内河船舶航行环境视景也在 VC++ 环境下以 OSG 为驱动平台做三维模型数据融合（[内河船舶航行环境视景三维仿真](https://www.scholarmate.com/S/FjhAPw)）。
- 优点：开源免费、跨平台、C++ 高性能、可深度定制；缺点：渲染画质落后于游戏引擎，需自建波浪/天气/后处理管线。

**(3) Unity / Unreal（当前主流）**
- **Unity 案例**：HR Wallingford（全球船舶导航仿真头部机构）用 **Unity Industry + HDRP** 升级其船舶操纵训练模拟器，整合自研水动力/波浪数值模型进可视化，训练方案交付时间"从数月缩短到数周"；Harwich Haven 港（年 35000 艘次、约占英国集装箱吞吐 40%）引航员每年至少 2 天在其模拟器上复训（[Unity 官方案例](https://unity.com/resources/hr-wallingford)）。
- **Unreal 案例**：Wärtsilä 2026 年 4 月发布的 **NTPRO 7 航海模拟器采用 Unreal Engine 5**（[openPR 市场报道](https://www.openpr.com/news/4614170/ship-bridge-simulator-market-accelerates-toward-us-4-93)）；CM Labs Vortex Studio 2019c 打通了 Unreal 与 MARIN 高保真操纵/耐波模型的连接（[Revolution in Simulation](https://revolutioninsimulation.org/news_items/cm-labs-releases-vortex-studio-update-2019c-2/)）；Epic 官方论坛有将外部船舶水动力引擎接入 Unreal 做风/浪/搁浅可视化的实践讨论（[Epic Developer Community](https://forums.unrealengine.com/t/maritime-ship-hydrodynamics-engine-implementation-of-existing-engine-into-unreal/1166614)）。
- **关键架构模式**：**视景引擎只负责渲染，操纵数学模型（MMG/CFD 水动力）作为外部模块通过插件/API 注入**——HR Wallingford 与 Vortex+MARIN 都是这一模式，与本项目"C 内核 + 外部 UI"结构同构。
- 优点：画质与沉浸感最强、VR/多屏原生支持、人才与资产生态大；缺点：商业授权（Unity Industry 按席位收费；UE 对仿真类有定制授权）、与 C/Fortran 水动力内核集成需自行开发中间层。

**(4) 商业全任务操纵模拟器（开箱即用）**
- Kongsberg K-Sim、Wärtsilä NTPRO（原 Transas）、VSTEP [NAUTIS](https://vstepsimulation.com/nautis-home/)（20+ 船型、15+ 环境）等，符合 STCW/DNV/IMO Model Course 标准，视景-操纵模型-教控一体化。
- 优点：零开发、认证齐全；缺点：百万级人民币采购、模型黑盒、无法嵌入自研 MMG 参数辨识流程。适合培训采购，不适合科研。

### 2.3 视景系统共性技术要点

- 地形建模：DEM + 卫星影像（洋山港案例用 Google Earth 取地形等高线，[造船技术 2020](http://zghypt.ijournals.cn/zcjs/article/abstract/20200117)）；
- 海面：Gerstner 波 / FFT（JONSWAP/PM 谱）叠加，船行波与尾迹单独建模；
- 多通道：n 台投影仪 + 柱幕/球幕几何校正与边缘融合，通道间帧同步（genlock）；
- 坐标与帧率：操纵仿真积分步长 $\Delta t$（典型 0.01–0.1 s）与渲染帧率（≥30 fps，VR 需 ≥90 fps）解耦，常用插值外推平滑运动。

---

## 3. Web 可视化与数字孪生

### 3.1 Three.js / Cesium 船舶运动三维展示

- **学术原型**：广东海洋大学团队提出基于数字孪生的船舶三维可视化平台概念设计，**用 WebGL + Three.js 实现浏览器端实时交互**（[Conceptual Design of a 3D Visualization Platform for Ships Based on Digital Twin Technology, 2024](https://www.researchgate.net/publication/379679105_Conceptual_Design_of_a_3D_Visualization_Platform_for_Ships_Based_on_Digital_Twin_Technology)）。
- **官方机构实践**：日本 NMRI（国立海事技术研究所）的 [Ship Design JS](https://www.nmri.go.jp/study/research_organization/fluid/apps/ship-design-js/) 门户全部用 JavaScript + **Three.js（3D）+ Plotly.js（曲线）** 实现船舶设计/水动力分析 Web 应用——证明"Three.js 管 3D 姿态、Plotly 管时序"是业界已验证的组合。
- **Cesium 侧**：Cesium 官方将自身定位为数字孪生 3D 地理空间底座，融合传感器数据流与 3D Tiles 实景模型（[Cesium Digital Twins](https://cesium.com/use-cases/digital-twins/)）；适合"船在真实地球坐标系中航行"的场景（AIS 航迹回放、港口级监控），不适合近距离精细船体渲染。
- 技术要点：浏览器端姿态插值用四元数 SLERP；数据链路 WebSocket/MQTT 推送 $\boldsymbol{x}(t)$ 帧；大屏方案常叠 ECharts/DataV 做 KPI 面板。

### 3.2 实时监控大屏与数字孪生案例

| 案例 | 内容 | 来源 |
|---|---|---|
| Kongsberg Digital 海事数字孪生（Vessel Insight 驱动） | 首个落地功能：**纵倾优化建议（trim advisory）、船舶 3D 可视化、船周态势感知（含气象）**；Höegh Autoliners 为首家试点客户（2022） | [The Maritime Executive](https://maritime-executive.com/corporate/kongsberg-digital-launching-digital-twin-for-maritime-industry)、[Hellenic Shipping News](https://www.hellenicshippingnews.com/kongsberg-digital-launching-digital-twin-for-maritime-industry-to-transform-shipping/) |
| Kongsberg Kognitwin | 能源/海事资产数字孪生 SaaS，与 Vår Energi（Goliat, 巴伦支海）、ExxonMobil 签约；海事院校 MAAP 引入 Kognitwin 做教学 | [LinkedIn/Kongsberg Digital](https://www.linkedin.com/posts/kongsbergdigital_we-have-secured-a-12-month-contract-with-activity-7268141650349031424-Brie)、[TransNav 2025 论文](https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-0f270bab-f045-4a20-b7d7-06bf4ba3f3df/c/21_Baylon_Santos_Digital_TransNav_19_4_2025.pdf) |
| 图扑软件 HT 数字孪生智慧航运 | 国产 Web 3D 引擎（HT for Web）：港口泊位调度三维可视化、船舶动力系统实时仿真监控、螺旋桨状态监控大屏 | [图扑官方博客](https://www.hightopo.com/blog/6003.html)、[CSDN 转载](https://blog.csdn.net/Hightopo/article/details/146336338) |
| 行业市场面 | 海事数字孪生市场主要玩家：Kongsberg、Wärtsilä、DNV、NAPA、ABB、Siemens 等；船桥模拟器市场 2035 年预计 49.3 亿美元 | [Precedence Research](https://www.precedenceresearch.com/digital-twin-in-marine-market)、[openPR](https://www.openpr.com/news/4614170/ship-bridge-simulator-market-accelerates-toward-us-4-93) |

- **数字孪生定义要点**（TransNav 2025）：物理对象（船、推进器、发动机）在数字空间的表达，靠实时数据流保持同步；在船舶/航运的典型应用为：性能监控与航速优化、设备预测性维护、纵倾/能效优化、训练仿真。
- **对本项目的意义**：Web 路线（Three.js + Plotly.js + WebSocket）是把"C 仿真内核 + Python 调参链"升级为"可分享的在线演示/监控"的最低成本路径，无需商业授权，且可复用现有 CSV/CSV-stream 输出。

---

## 4. 实时与人在环仿真（HIL / 操舵模拟器 / VR/AR）

### 4.1 硬件在环（HIL）

- **定义与价值**：真实控制器（自动舵/操舵仪）接入实时仿真机，仿真机运行船舶动力学模型并回传传感器信号，在实船试验前验证控制器鲁棒性。DNV 提供面向海事控制系统的 HIL 测试服务，覆盖 **power management、steering（操舵）** 等系统的错误与鲁棒性检验（[DNV HIL Testing for Marine Systems](https://www.dnv.us/services/hil-testing-for-marine-systems-82952/)）；HIL 可在接近真实工况下实时验证硬件与控制系统（[Tree-C 综述](https://www.tree-c.nl/general/hardware-in-the-loop-simulators-for-marine-environments-explained/)）。
- **学术案例**：船舶 $H_\infty$ 自动舵经 HIL 仿真评估（[Springer 2019](https://link.springer.com/article/10.1007/s42452-019-1400-9)）；自主帆船航路点控制用 HIL 诊断实海况行为（[MDPI JMSE 2023](https://www.mdpi.com/2077-1312/11/6/1104)）。
- **实时性要求**：HIL 要求模型在实时目标机（Speedgoat/dSPACE/OPAL-RT）上以固定步长运行，满足
$$\text{每步计算耗时} < \Delta t\;(\text{典型 }1\text{–}10\ \text{ms})$$
本项目的 C 语言 MMG 内核天然满足该约束（单步微秒级），具备升级为 HIL 被控对象模型的条件。

### 4.2 操舵/船桥模拟器（人在环, HITL）

- 全任务船桥模拟器（K-Sim、NTPRO、NAUTIS）即人在环：真人操舵 → 操纵模型解算 → 视景/仪表反馈。标准体系为 STCW 公约 + DNV 模拟器认证 + IMO Model Course（[中文综述](https://m.fx361.com/news/2018/0531/19231833.html)）。
- 训练价值量化：HR Wallingford 案例中，模拟器使"极限工况下无风险训练"成为可能，引航员每年至少 2 天模拟器复训；苏伊士堵船事件（2021，日均 96 亿美元货物延误）被引为操纵训练必要性的标志性案例（[Unity/HR Wallingford](https://unity.com/resources/hr-wallingford)）。

### 4.3 VR / AR 应用

- **VR 船桥**：CAL-TEK 将 VR 头显集成进船桥模拟器，突破实体模拟器昂贵、场地受限的瓶颈（[I3M/HMS 2024 案例](https://www.cal-tek.eu/proceedings/i3m/2024/hms/012/)）；HMD 方案相比传统 CAVE 成本低、部署灵活（[TIB edocs 论文](https://edocs.tib.eu/files/e01mr21/1772582883.pdf)）。
- **副作用需评估**：MDPI 2025 对照研究显示 VR 船桥模拟器存在**模拟器眩晕（simulator sickness）**风险，症状与触发因素已被系统量化，机构引入 VR 培训需针对性设计（[MDPI Applied Sciences 2025](https://www.mdpi.com/2076-3417/15/16/9123)）。VR 沉浸综述亦列出视觉疲劳、心理负荷等工效学风险（[ResearchGate 综述](https://www.researchgate.net/publication/362048575_A_narrative_review_of_immersive_virtual_reality's_ergonomics_and_risks_at_the_workplace_cybersickness_visual_fatigue_muscular_fatigue_acute_stress_and_mental_overload)）。
- **市场信号**：船桥模拟器市场向 XR/VR 快速迁移，Wärtsilä NTPRO 7（2026-04）以 UE5 + 高级可视化为主打（[openPR](https://www.openpr.com/news/4614170/ship-bridge-simulator-market-accelerates-toward-us-4-93)）。

---

## 5. 代表性 MMG 仿真平台与开源项目

### 5.1 学术/商业平台

| 平台 | 机构 | 模型体系 | 可视化 | 备注 |
|---|---|---|---|---|
| **MSS (Marine Systems Simulator)** | NTNU (Fossen) | MATLAB/Simulink 船舶、AUV、USV、浮体模型 + GNC 模块，支持实时仿真 | MATLAB 图形 + Simulink 示波器 | 开源，配套 Fossen《Handbook of Marine Craft Hydrodynamics and Motion Control》(Wiley)（[fossen.biz/MSS](https://www.fossen.biz/MSS/)、[MathWorks FileExchange](https://www.mathworks.com/matlabcentral/fileexchange/86393-marine-systems-simulator-mss)、[GitHub 镜像](https://github.com/cybergalactic/FossenHandbook)） |
| **ShipX / VERES** | SINTEF（原 MARINTEK） | 耐波性频域（VERES: 运动与总体载荷、短期/长期统计）+ **ShipX 已扩展为全 6DOF 时域模拟器，可执行任意操纵** | 自带后处理 | 商业软件（[SINTEF ShipX](https://www.sintef.no/en/software/shipx/)、[VERES](https://www.sintef.no/en/software/shipx/shipx-vessel-responses-veres/)） |
| ShipMo3D | ProteusDS (DRDC 背景) | 任意海况下船舶前进运动评估工具集 | 3D 可视化 | 商业（[proteusds.com](https://proteusds.com/shipmo3d-toolset/)） |
| MANSIM 等自研代码 | 各高校（如 ITU） | 模块化 MMG + 约束模试验导数 | 自研绘图 | 论文级（[ITU 论文](https://polen.itu.edu.tr/bitstreams/37584b37-0623-4785-b39c-bb9045a1ef65/download)） |

### 5.2 GitHub 开源 MMG 实现（直接可引用/对比）

| 项目 | 语言 | 内容 | 可视化方式 | 链接 |
|---|---|---|---|---|
| **ShipMMG/shipmmg** | Python（PyPI 可装，`pip install shipmmg`，MIT） | 日本 JASNAOE "操纵预报数学模型标准化"研究委员会的 MMG 标准模型实现；支持 KVLCC2 等标模、旋回/Z 形仿真 | Matplotlib 航迹图/时序图（Jupyter 示例） | [GitHub](https://github.com/ShipMMG/shipmmg)、[PyPI](https://pypi.org/project/shipmmg/)、[文档](https://shipmmg.github.io/shipmmg/) |
| **nikpau/pymaneuvering** | Python | **MMG 标准模型 + Abkowitz 模型**，深水/浅水（内河）操纵仿真；引用 Yasukawa & Yoshimura (2015) | 时序/航迹绘图 | [GitHub](https://github.com/nikpau/pymaneuvering) |
| **GitRepJo/mmg** | C++ | 3DOF MMG 模型仿真（日本造船学会体系） | 输出数据外部绘图 | [GitHub](https://github.com/GitRepJo/mmg) |
| **WangziMax/ship_mmg** | Web（JS） | **基于 Web 的 MMG 操纵模拟器**：输入舵角时序 $\delta(t)$，在线仿真船舶操纵状态 | 浏览器端航迹动画 | [GitHub](https://github.com/WangziMax/ship_mmg) |

- 学术参照：arXiv 2024 综述 *Perspective on the Marine Simulator for Autonomous Vessel Development* 系统讨论了面向自主船开发的海洋模拟器形态（模型保真度-可视化-人在环的组合），并回溯引用 Yasukawa & Yoshimura (2015) MMG 标准方法（[arXiv:2407.19673](https://arxiv.org/html/2407.19673v1)）。
- MMG 核心方程（供报告引用，[Yasukawa & Yoshimura 2015](https://arxiv.org/html/2402.09009v1) 参考文献条目）：
$$\begin{cases}
(m+m_x)\dot{u} - (m+m_y)v r = X_H + X_P + X_R + X_A + X_W\\
(m+m_y)\dot{v} + (m+m_x)u r = Y_H + Y_R + Y_A + Y_W\\
(I_{zz}+J_{zz})\dot{r} = N_H + N_R + N_A + N_W
\end{cases}$$
其中下标 $H,P,R,A,W$ 分别为船体、螺旋桨、舵、空气（风）、波浪分量——模块化结构正是 MMG 名称（Maneuvering Modeling Group）的由来，也决定了可视化需按模块提供分量级曲线对比（参数辨识误差定位的关键手段）。

---

## 6. 横向对比总表

> 评分：★（差/低）→ ★★★★★（优/高）。"数据吞吐"指单位时间可渲染/传输的数据量承载力；"工程门槛"★越高表示门槛越低（易上手）。

| 方案 | 代表工具 | 开发成本 | 实时性 | 沉浸感 | 数据吞吐 | 工程门槛（低门槛=高分） | 适用场景 |
|---|---|---|---|---|---|---|---|
| 静态时域出图 | MATLAB / Matplotlib | 极低（脚本级） | ★（离线） | ★ | ★★★ | ★★★★★ | 论文/试验报告、参数辨识出图 |
| 交互式分析面板 | Plotly/Dash、Bokeh | 低（百行级 Python） | ★★★（秒级刷新） | ★ | ★★★（WebGL 可到 10⁶ 点） | ★★★★ | 结果评审、调参过程监控 |
| 桌面实时曲线 | PyQtGraph | 低 | ★★★★★（微秒级） | ★ | ★★★★ | ★★★★ | C 内核在线监视、HIL 调试 |
| 专用视景引擎 | Creator+Vega Prime / OSG | 高（C++ 开发+商业授权） | ★★★★ | ★★★（画质陈旧） | ★★★★ | ★★ | 多通道环幕操纵模拟器、传感器视景 |
| 游戏引擎视景 | Unity (HDRP) / Unreal 5 | 中（数周，见 HR Wallingford 案例） | ★★★★（≥60fps） | ★★★★★ | ★★★★ | ★★★ | 培训模拟器、对外演示、VR/AR |
| Web 3D | Three.js / Cesium + Plotly.js | 中低（前端 JS） | ★★★（WebSocket 流） | ★★★ | ★★★ | ★★★★ | 在线演示、数字孪生大屏、零安装分发 |
| 商业全任务模拟器 | K-Sim、NTPRO、NAUTIS | 采购成本极高（百万级） | ★★★★★ | ★★★★★ | ★★★★★ | ★★★★（开箱即用但黑盒） | 船员培训认证（STCW），不适合科研 |
| HIL 实时仿真 | Speedgoat/dSPACE/OPAL-RT + C 模型 | 高（设备+集成） | ★★★★★（硬实时，步长 1–10ms） | ★ | ★★★ | ★★ | 自动舵控制器装船前验证 |
| 开源 MMG 库 | shipmmg / pymaneuvering / GitHub-mmg | 极低（pip/编译即用） | ★★（离线批量） | ★ | ★★ | ★★★★★ | 算法验证、与本项目结果互验 |

### 关键结论（供报告直接引用）

1. **视景与模型解耦是业界标准架构**：HR Wallingford（Unity）、Vortex+MARIN（Unreal）均把 MMG/水动力模型作为外部模块注入渲染引擎——本项目"C 内核 + 外部可视化"的架构与之同构，升级路径清晰。
2. **"Three.js（3D 姿态）+ Plotly.js（时序曲线）"是官方机构验证过的 Web 组合**（日本 NMRI Ship Design JS），是本项目实现在线演示/数字孪生的最低成本路线。
3. **交互式分析首选 Plotly/Dash，实时监控首选 Bokeh Server 或 PyQtGraph**；10⁵ 点以上需 WebGL 渲染（scattergl）或 Datashader。
4. **VR 操纵模拟器沉浸感显著但存在模拟器眩晕风险**（MDPI 2025 对照研究量化），引入培训前需做症状评估与设计缓解。
5. **开源 MMG 生态成熟**：shipmmg（Python/JASNAOE 标准）、pymaneuvering（MMG+Abkowitz 深浅水）、GitHub C++ 实现可作为本项目 C 内核的交叉验证基准；ShipX/VERES 与 MSS 分别代表商业 6DOF 时域模拟与学术 MATLAB 工具链两端。

---

## 参考来源

1. Kupraty O., *Mathematical modeling of the trajectory of a ship* (MATEC 2021) — https://www.matec-conferences.org/articles/matecconf/pdf/2021/08/matecconf_istsml2021_01015.pdf
2. Siemens 社区：turning circle 绘图 — https://community.sw.siemens.com/s/question/0D54O00008ABE5LSAX/how-can-i-plot-the-turning-circle-how-to-plot-the-cg-data-when-the-ship-is-rotating-for-ship-maneuvering-test-i-have-attached-a-picture-for-example
3. GeeksForGeeks：Bokeh vs Plotly — https://www.geeksforgeeks.org/which-one-is-better-bokeh-or-plotly/
4. Paul Iacomi：Plotly vs. Bokeh — https://pauliacomi.com/2020/06/07/plotly-v-bokeh.html
5. Stack Overflow：Dash 实时动画 — https://stackoverflow.com/questions/63589249/plotly-dash-display-real-time-data-in-smooth-animation
6. 黄伟等：Creator/Vega Prime 在船舶动力装置视景仿真系统中的应用 — https://www.semanticscholar.org/paper/Creator%EF%BC%8FVega-Prime%E5%9C%A8%E8%88%B9%E8%88%B6%E5%8A%A8%E5%8A%9B%E8%A3%85%E7%BD%AE%E8%A7%86%E6%99%AF%E4%BB%BF%E7%9C%9F%E7%B3%BB%E7%BB%9F%E4%B8%AD%E7%9A%84%E5%BA%94%E7%94%A8-%E9%BB%84%E4%BC%9F-%E6%88%B4%E4%BD%99%E8%89%AF/a3d24f7b1c88e4ed9027c97eebaec3a907f189e4
7. 基于 Vega 的双通道船舶甲板重吊视景仿真系统（万方） — https://d.wanfangdata.com.cn/Periodical/jckxjs201205014
8. 内河船舶操纵模拟器视景系统的建模与仿真（参考网） — https://m.fx361.com/news/2018/0531/19231833.html
9. 内河船舶航行环境视景三维仿真（OSG） — https://www.scholarmate.com/S/FjhAPw
10. 船舶航行复杂周围环境图像三维仿真（Vega SensorVision） — https://html.rhhz.net/jckxjsgw/html/73710.htm
11. 船舶操纵模拟器上海洋山港港区三维视景仿真（造船技术 2020） — http://zghypt.ijournals.cn/zcjs/article/abstract/20200117
12. Unity × HR Wallingford 案例 — https://unity.com/resources/hr-wallingford
13. CM Labs Vortex Studio 2019c（Unreal + MARIN） — https://revolutioninsimulation.org/news_items/cm-labs-releases-vortex-studio-update-2019c-2/
14. Epic 论坛：船舶水动力引擎接入 Unreal — https://forums.unrealengine.com/t/maritime-ship-hydrodynamics-engine-implementation-of-existing-engine-into-unreal/1166614
15. openPR：船桥模拟器市场（NTPRO 7 / UE5） — https://www.openpr.com/news/4614170/ship-bridge-simulator-market-accelerates-toward-us-4-93
16. VSTEP NAUTIS — https://vstepsimulation.com/nautis-home/
17. ResearchGate：基于数字孪生的船舶三维可视化平台概念设计（WebGL+Three.js） — https://www.researchgate.net/publication/379679105_Conceptual_Design_of_a_3D_Visualization_Platform_for_Ships_Based_on_Digital_Twin_Technology
18. NMRI Ship Design JS（Three.js + Plotly） — https://www.nmri.go.jp/study/research_organization/fluid/apps/ship-design-js/
19. Cesium Digital Twins — https://cesium.com/use-cases/digital-twins/
20. The Maritime Executive：Kongsberg 海事数字孪生 — https://maritime-executive.com/corporate/kongsberg-digital-launching-digital-twin-for-maritime-industry
21. Hellenic Shipping News：Kongsberg 数字孪生 — https://www.hellenicshippingnews.com/kongsberg-digital-launching-digital-twin-for-maritime-industry-to-transform-shipping/
22. Baylon & Santos, *Digital Twin Technology in Maritime* (TransNav 2025) — https://yadda.icm.edu.pl/baztech/element/bwmeta1.element.baztech-0f270bab-f045-4a20-b7d7-06bf4ba3f3df/c/21_Baylon_Santos_Digital_TransNav_19_4_2025.pdf
23. Precedence Research：Digital Twin in Marine Market — https://www.precedenceresearch.com/digital-twin-in-marine-market
24. 图扑软件：HT 数字孪生智慧航运 — https://www.hightopo.com/blog/6003.html
25. DNV：HIL Testing for Marine Systems — https://www.dnv.us/services/hil-testing-for-marine-systems-82952/
26. Tree-C：Hardware-In-The-Loop Simulators For Marine Environments — https://www.tree-c.nl/general/hardware-in-the-loop-simulators-for-marine-environments-explained/
27. Springer：Scalar H∞ autopilot synthesis and HIL evaluation — https://link.springer.com/article/10.1007/s42452-019-1400-9
28. MDPI JMSE：HIL Simulator for Autonomous Sailboat — https://www.mdpi.com/2077-1312/11/6/1104
29. MDPI Applied Sciences：Simulator Sickness in Maritime Training (VR vs full-mission) — https://www.mdpi.com/2076-3417/15/16/9123
30. CAL-TEK：VR in Ship Bridge Simulators (I3M 2024) — https://www.cal-tek.eu/proceedings/i3m/2024/hms/012/
31. TIB edocs：HMD 船舶操纵训练论文 — https://edocs.tib.eu/files/e01mr21/1772582883.pdf
32. MSS 官网（Fossen） — https://www.fossen.biz/MSS/ ；MathWorks FileExchange — https://www.mathworks.com/matlabcentral/fileexchange/86393-marine-systems-simulator-mss ；GitHub — https://github.com/cybergalactic/FossenHandbook
33. SINTEF ShipX — https://www.sintef.no/en/software/shipx/ ；ShipX VERES — https://www.sintef.no/en/software/shipx/shipx-vessel-responses-veres/
34. ProteusDS ShipMo3D — https://proteusds.com/shipmo3d-toolset/
35. ShipMMG（GitHub / PyPI / 文档） — https://github.com/ShipMMG/shipmmg ；https://pypi.org/project/shipmmg/ ；https://shipmmg.github.io/shipmmg/
36. nikpau/pymaneuvering — https://github.com/nikpau/pymaneuvering
37. GitRepJo/mmg — https://github.com/GitRepJo/mmg
38. WangziMax/ship_mmg（Web MMG 模拟器） — https://github.com/WangziMax/ship_mmg
39. arXiv:2407.19673：Perspective on the Marine Simulator for Autonomous Vessel Development — https://arxiv.org/html/2407.19673v1
40. ITU：MANSIM MMG 自由自航模仿真论文 — https://polen.itu.edu.tr/bitstreams/37584b37-0623-4785-b39c-bb9045a1ef65/download
