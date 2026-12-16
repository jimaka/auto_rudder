# ROS1 试航数据采集台使用说明

> 文档版本：V2.0<br>
> 适用软件：ROS1 试航数据采集台（含动作流程预览、66 动作参数化航次序列、完成后自动保存、双推进器独立/同步、连续/单帧控制与可选录后联动）<br>
> 运行环境：Ubuntu 20.04 x86_64、ROS Noetic、Python 3.8/Tkinter<br>
> 离线阅读：[PDF 版使用说明](../../../pdf_output/control_tools_ros1_trial_ui_README.pdf)
> 图文指南：[测试与使用指南](测试与使用指南.md) · [PDF 版](../../../pdf_output/control_tools_ros1_trial_ui_测试与使用指南.pdf)

依据《1800吨散货船_航行数据采集动作表_建模补全版_V2.1》实现。适用于双全回转推进器船舶的水平面三自由度运动数据采集，运行环境为 **Ubuntu 20.04 x86_64 + ROS1 Noetic + Python 3.8/Tkinter**。

## 快速操作入口

**ROS1 动画闭环仿真**在仓库根目录执行 `./control/tools/ros1_trial_ui/bridge.sh --docker`。用 Tk 采集台发令，浏览器实时看船位、航迹、指令和反馈，rosbag 保存原始话题。见[第 7.3 节](#73-ros1-动画闭环仿真)。

**离线交互动画**可直接在浏览器打开 [animation/index.html](animation/index.html)。拖动油门和方位角即可操船，也可选择 66 个试航动作演示。全程无需 ROS。见[界面截图](images/08_offline_animation.png)和第 7.2 节。

**只采集数据：** 启动 `run.sh` → 连接 ROS → 填写试验信息并选择话题 → 开始采集 → 标记事件/子段 → 结束并保存 → 执行 `audit.py`。

**发送一帧控制命令：** 进入“控制输出”→ 取得唯一控制权并核对限幅 → 选择同步或独立模式 → 设置左右命令 → 点击“发送一次控制命令”并确认。单帧发送不会自动归零，需要停止时点击“停止并发送零指令”。

**连续控制：** 点击“启用手动输出”后以 10 Hz 发布；调整命令会实时生效；点击“停用手动输出并归零”结束。详细步骤和安全前提见第 3 节。

**主动急停：** 在“控制输出”页点击“主动急停”，确认后执行双机 0% 五帧 → 双机 +180° → 双机实际 |角度| 均 >150° → 双机 70%。70% 会持续输出，必须再点击“停止并发送零指令”结束；详见第 3.5 节。

**66 动作航次序列：** 先在 `sequence_params.json` 冻结参数卡，再在“控制输出”页勾选“开始采集后执行所选航次序列”。rosbag 就绪后按实际反馈、稳定窗口和超时逐段输出；正常完成后自动归零并保存为未评估，异常按中断保存，下一动作由人工确认启动；详见第 3.6 节。

**66 组模拟数据人工测试：** 运行 `simulate.sh`，工具会启动隔离 ROS Master、20 Hz 模拟话题和真实采集 UI。选择任一动作后，模拟器自动跟随 run 元数据与阶段事件生成反馈；详见第 7.1 节。

> 采集功能只订阅话题并录制 rosbag；试验元数据与事件使用独立话题。“控制输出”页可在用户明确确认后，向 `/control/control_cmd` 持续（10 Hz）或单帧发布 `elane_msgs/ControlCmd`，**默认禁用**。可选的录后联动分为固定当前命令和 66 动作参数化航次序列，两种模式互斥且默认关闭。现场必须具备独立应急停车措施，并按已批准、已标定的试验方案执行。

## 1. 功能与采集内容

- 内置 P00 与 A01—G06 共 66 个正式试验条目；自动固定 `calibration/train/val/test` 归属。
- 自动生成 `日期_会话_动作编号_重复序号` 形式的 `run_id`，已有目录拒绝覆盖。
- 每条 run 保存 `segment_id / plan_cell_id / split`、参数卡版本、会话、载况、环境、记录人等信息。
- 支持不中断录包地新建子段，子段继承同一 `run_id` 和 `split`。
- 支持初态、指令变化、反向、对水/对地过零、稳定、恢复、人工干预和异常终止等事件。
- 实时显示位置、艏向、`u/v/r`、左右推进器油门/方位/转速及最近 120 秒曲线。
- 双推进器手动输出：左右独立控制，或左机主控、右机同步跟随；油门范围 0—100%，方位角范围 -180°～+180°，支持软件限幅和连续零指令停止。
- 动作流程预览：选择试验编号后显示对应油门/推进与舵角/方位变化步骤，可选填写 P00 数值映射；预览本身不发令。
- 66 动作参数化航次序列：可选在录包后执行对应动作，按实际反馈、动作类型和完整稳定窗口换段，带参数卡版本核对、油门/方位变化率、反馈超时、人工停止和急停抢占保护；正常完成自动保存，异常按中断保存，下一动作由人工启动。
- 主动急停：按零油门、转舵到位、70% 主动制动的顺序执行，带双机实际角度门限、反馈超时保护和全程事件追溯。
- 停止时正常关闭 rosbag，生成事件日志、清单和 SHA-256；离线审计核心话题与 `run_id` 追溯。

两条强制记录的话题及已确认的消息类型：

| 话题 | 消息类型 | 主要数据 |
|---|---|---|
| `/localization/fusion_pose` | `elane_msgs/FusionPoseStamped` | ENU `x/y`、`rpy.yaw`、船体 `velocity.x/y`、`angular_velocity.z`，原始消息还包括姿态、加速度等 |
| `/system/chassis_feedback` | `elane_msgs/ThrusterFeedback` | 左右实际油门、方位角、转速、扭矩、功率、驾驶模式等 |

`/control/control_cmd`（`elane_msgs/ControlCmd`）为**默认勾选的可选话题**，用于保存左右推进器油门、方位、侧推与舵角指令。取消勾选后，录制启动和审计均不要求该话题存在；如需分析指令—反馈延迟或保留手动输出，应保持勾选。

界面默认还勾选以下可选话题；未发布时不会阻止采集，但审计会给出警告：

| 可选话题 | 采集用途 |
|---|---|
| `/control/control_cmd` | 左右推进器指令；默认勾选，可取消 |
| `/control/debug_msg` | 控制器参考、输出与跟踪误差 |
| `/state/controller_state` | 执行状态与控制方式追溯 |
| `/system/joy_stick_control` | 手柄指令与人工干预 |
| `/planning/trajectory` | 规划轨迹与速度参考 |
| `/localization/fusion_pose_wgs84` | WGS84 船位 |
| `/assist_nav/localization` | 原始 SOG/STW、航向与定位质量 |
| `/draught_observation_results_topic` | 吃水观测与载况证据 |

文档要求的对水速度、风、流、水深、推力、限幅与故障等连续量，应在“ROS 话题”页通过“添加”选择**本船实际存在**的话题。不同船舶的话题名可能不同，本工具不虚构这些测量，也不将对地速度自动当作对水速度。

## 2. 界面说明

![正在采集的主界面](images/01_main.png)

*图 1：目标容器内的真实 Tk 窗口。图中数值由自动化接口测试发布，仅用于展示，不是实船数据。*

主界面分为四部分：

1. 左侧填写试验、载况、环境并选择话题。带 `*` 的字段必须填写；未知数值留空，不能用 0 代替。
2. 右侧上方显示实时状态，下方三幅图依次显示船体运动、实际方位角、实际与指令油门。角度曲线的单位为度，`r` 的显示单位为度每秒；bag 中始终保留原始消息与单位。
3. 中下部是关键事件按钮。先写备注再点击事件；人工干预和异常终止强制要求备注。
4. 底部依次执行开始、结束保存和新建子段。测试条目开始前会要求确认方案已冻结。

![ROS 话题选择](images/02_topics.png)

*图 2：核心话题锁定与可选话题状态；未发布的可选项会在审计中保留警告。*

“记录”列为“必需”的两条核心话题不能取消；`/control/control_cmd` 显示为“是”，双击可切换为“否”。其他可选话题也可双击切换。表格同时显示消息类型、接收频率、帧数和距今时间。界面频率只用于发现断流，不是传感器时钟同步证明。

### 2.1 动作流程预览

![动作油门与舵角变化流程](images/04_flow.png)

*图 3：选择 B01 后的流程预览；低档默认显示 0—20%，示例将中幅角映射为 30°，仅用于界面检查。*

每次在“试验信息”页选择动作编号后，界面自动打开“流程预览”页，按步骤显示：

- 原动作阶段及对应的油门/推进变化；
- 舵角/方位变化、左右方向和回中配置；
- 可选的 P00 数值映射，包括前进低/中/较高档、倒航档以及小/中/较大幅角。低档默认显示 0—20%，中档默认显示 20—50%，较高档默认显示 50—70%；填写具体预览值时必须位于对应区间内。倒航档和角度等未定义项留空时显示 `P00` 占位，所有映射仅替换当前预览。

表格支持横向滚动。复合动作、保持时间、变化率、倒车方式和角度符号仍以冻结的 P00 与试验方案为准。预览不会写入控制页，也不会自动发布命令；点击“返回试验信息”可继续填写采集信息。

## 3. 双推进器手动控制

![双推进器独立控制界面](images/03_control.png)

*图 4：关闭同步后的独立控制示例。图中数值来自隔离 ROS 测试，未发送至真实推进器。*

### 3.1 控制模式

| 模式 | 操作 | 输出关系 |
|---|---|---|
| 同步控制 | 勾选“同步控制”，只编辑左机；右机输入框自动锁定 | 右机油门、方位角始终跟随左机 |
| 独立控制 | 取消勾选“同步控制” | 左右油门、左右方位角四路分别设定 |

界面默认勾选同步，所有设定初值为 0。拖动滑块或编辑数字框会更新设定；点击“启用手动输出”后以 10 Hz 持续发布，点击“发送一次控制命令”则只发布一帧。油门接口范围为 0—100%，方位角接口范围为 -180°～+180°；软件限幅默认均为最大值，可在页面顶部下调。**这些默认值只是接口允许范围，不是本船安全推荐值；实际限幅必须采用 P00 和现场批准值。**

### 3.2 消息映射

| `elane_msgs/ControlCmd` 字段 | 界面输入 | 范围与说明 |
|---|---|---|
| `port_thruster_throttle` | 左机油门 | 0～100，整数百分比；负值会被拒绝 |
| `starboard_thruster_throttle` | 右机油门 | 0～100，整数百分比；负值会被拒绝 |
| `port_thruster_angle` | 左机方位角 | -180～+180° 整数，可按本次限幅收窄 |
| `starboard_thruster_angle` | 右机方位角 | -180～+180° 整数，与左机相同 |
| `bow_thruster_throttle` | 不使用 | 固定 0 |
| `port_rudder_angle` | 不使用 | 固定 0 |
| `starboard_rudder_angle` | 不使用 | 固定 0 |

`header.stamp` 使用 ROS 当前时间，`header.seq` 逐帧递增，`header.frame_id=RotateThruster`，与 `ship_control` 的全回转推进器接口一致。界面不额外做角度偏置、正号取反或推力映射；输出就是页面显示的整数值，必须事先核对本船标定。手动页也不提供自动变化率限制或换向序列，操作者必须按 P00 冻结的速率和平稳换向规则调整命令。

### 3.3 启用与停止

1. 按现场规程停止自动驾驶、手柄等其他控制源，确认已经取得唯一控制权，并准备好独立应急停车。
2. 核对实际反馈、控制模式、正负号和软件限幅，先选择同步或独立模式，再设定四路值。
3. 点击“启用手动输出”，在确认框中再次核对左右命令。若检测到其他节点正在发布 `/control/control_cmd`，工具会列出节点并拒绝启动，避免多源争抢。该检查发生在启用时，不能替代现场控制源管理。
4. 运行中可调整命令。非法数值或超出本次限幅时，工具停止输出并发送零指令，不继续使用旧设定。
5. 点击“停用手动输出并归零”或“停止并发送零指令”，发布线程停止后连续发送 5 帧全零 `ControlCmd`。结束采集、关闭窗口前也会先执行停止。
6. 正在录制时，启动和停止分别写入 `manual_control_enable`、`manual_control_stop` 事件；只有勾选 `/control/control_cmd` 采集时，连续命令本身才记录在同一 run 的该话题中。取消采集不会禁止手动发送，但 bag 中不会包含这些原始控制帧。

如只需发送一帧，点击“发送一次控制命令（单帧，不自动归零）”。工具会等待订阅者完成 ROS 连接（最多 2 秒），然后只发布一帧；连接超时会明确报错，不会假装已发送。单帧模式不启动连续线程，也不自动发送零指令，正在录制时写入 `manual_control_single` 事件。连续输出期间该按钮自动禁用，停止连续输出后恢复可用。

**安全边界：**零指令是否等于安全状态取决于底层控制器；零油门与方位回中也不能混为一谈。断网、ROS Master 故障、发布异常或进程崩溃时，本工具无法保证零指令送达。界面停止按钮不是独立安全回路，任何时候都不能替代现场应急停车和推进器自身的通信超时保护。

### 3.4 开始采集后自动输出当前命令（可选，默认关闭）

1. 在“控制输出”页完成控制权接管和限幅核对，设置同步/独立模式及左右机命令，再勾选“开始采集后自动输出当前命令”。勾选后会强制记录 `/control/control_cmd`，预约期间不能取消该话题。
2. 点击“开始采集”后，确认框会列出点击时的左右机油门和方位角。只有确认后才开始创建 run；此时不会提前发令。自动联动启动期间命令输入暂时锁定，启动成功或失败后恢复。
3. rosbag 就绪后，工具等待当前已注册的控制话题订阅者完成连接（最多 2 秒），再以 10 Hz 发布确认时的命令。启动后调整控制页数值仍按现有规则实时更新；非法值会停止输出并发送零指令。
4. 启动事件写为 `manual_control_enable`，备注带“录后自动输出”及命令快照。结束采集和关闭窗口仍先停止输出并发送 5 帧零指令，对应 `manual_control_stop`。
5. 若控制权检查、消息加载、订阅连接或控制启动失败，工具写入 `manual_control_error`，停止控制并尝试将本次 run 以 `interrupted` 正常收尾；若收尾本身失败，界面保留异常 run 并提示后续处置。
6. 该选项只联动控制页当前设定，不读取动作流程。需要根据所选动作自动换档时，使用第 3.6 节的独立航次序列选项；两种录后模式互斥。

### 3.5 主动急停：零油门 → 转舵 → 70% 主动制动

![主动急停 70% 制动阶段](images/05_emergency.png)

*图 5：隔离 ROS 测试中的主动急停；左右实际角度为 151° / -160°，满足双机绝对值均大于 150° 后才进入 70% 阶段。*

点击“主动急停：0% → +180° → 70%”后，界面要求再次确认控制权和完整序列。当前软件限幅必须至少允许油门 70% 和方位角 ±180°，其他节点正在发布 `/control/control_cmd` 时拒绝启动。确认后由独立后台线程执行：

1. **零油门保持原方位**：双机油门设为 0%，左右方位保持点击前的设定值，连续发布至少 5 帧。
2. **双机转舵**：双机油门保持 0%，左右方位指令均设为 +180°。
3. **检测实际角度**：读取 `/system/chassis_feedback` 的左右实际方位，只有两者均满足 `abs(angle) > 150°` 才继续；单机等 150°、只有一个机到位或使用指令角度均不满足条件。
4. **主动制动**：双机油门设为 70%，方位保持 +180%，并持续发布。该阶段不会自动归零或自动结束，必须再点击“停止并发送零指令”，由工具停止序列并发送 5 帧全零 `ControlCmd`。

保护与异常处置：

- 转舵到位等待最长 10 秒；反馈按界面接收时间计算，允许最大龄期为 0.5 秒。
- 等待期间反馈超龄或到位超时、70% 阶段反馈中断时，状态机切回双机 0% / +180°，并记录 `emergency_stop_aborted`。
- 状态机运行期间锁定普通命令输入，拒绝其他手动启动、单帧发送和命令修改。
- 开始、转舵、70% 阶段、异常中止和人工取消分别写入 `emergency_stop_start`、`emergency_stop_rotate`、`emergency_stop_thrust`、`emergency_stop_aborted` 和 `emergency_stop_cancel`；状态机内部异常另记 `emergency_stop_error`。
- 网络、ROS Master、发布线程或进程异常可能导致命令无法送达。该按钮是主动制动序列，不是独立安全回路，也不能证明船舶已经安全停车；现场独立应急停车和推进器自身通信超时保护始终必须有效。

### 3.6 66 动作参数化航次序列（可选，默认关闭）

该模式把所选动作转换为左右推进器控制序列，已覆盖 **A01—G06 全部 66 个正式动作**。阶段定义位于 `sequence_catalog.py`，公共档位、角度、变化率、反馈阈值和时间窗口位于 `sequence_params.json`，不读取流程预览页的临时映射。A01—A03 的基础序列为：

| 动作 | 阶段顺序（双机油门 / 方位角） |
|---|---|
| A01 | `0%/0° 初态 → 10%/0° 低档 → 0%/0° 恢复` |
| A02 | `0%/0° 初态 → 35%/0° 中档 → 0%/0° 恢复` |
| A03 | `10%/0° 初始低档 → 35%/0° 中档 → 10%/0° 低档返回 → 0%/0° 恢复` |

其余动作包括较高档变速、左右转向、S 弯、正反向换向、双机独立激励、横移/回转和小角扫描。完整数值见《[66动作左右机油门与方位角建议表](../../../pdf_output/1800吨散货船_66动作左右机油门与方位角建议表_P00讨论稿.pdf)》，实际执行以本目录中的版本化序列和参数文件为准。

操作步骤：

1. 在 `sequence_params.json` 中填写经 P00 标定和审批的参数，冻结 `sequence_version` 与 `parameter_card_version`。试验信息页的参数卡版本必须与文件完全一致。
2. 选择 A01—G06 的任一动作，在“控制输出”页勾选“开始采集后执行所选航次序列”。勾选后强制记录 `/control/control_cmd`，并与“自动输出当前命令”选项互斥。
3. 点击“开始采集”，核对动作、参数卡版本、阶段命令、最短时间和超时。阶段超过 10 个时确认框只显示首尾摘要，完整内容应通过流程和参数文件复核。确认前不会创建 run 或发令。
4. rosbag 就绪并确认控制话题订阅者已连接后，才启动 10 Hz 输出和序列状态机。序列启动后不再重复刷新订阅，避免反馈观测被重置。
5. 正常完成后发送 5 帧全零，自动写入 `run_end`、关闭 rosbag 并生成校验值，覆盖状态保存为 `not_assessed`。异常中止时按 `interrupted` 自动保存。保存结束后界面才允许人工选择并启动下一动作，不会自动续跑。

参数与换段判据：

- `response_time_constant_s` 为实船时间常数。A01—A03 普通目标阶段的最短输入时间取 `max(动作最短时长, 4×时间常数+稳定窗口)`，不能只按固定秒数提前换段。
- `throttle_rate_pct_s` 和 `angle_rate_deg_s` 分别限制油门和方位角斜坡变化率；当前斜坡命令到达后才继续评估状态判据。急停和人工停止立即接管，不等待斜坡结束。
- 直航段检查实际执行器、`v/r` 和纵荡速度稳定窗口；稳定转向段检查实际 `r` 的方向、幅值和波动；正反向换向段检查 `u` 的符号；横移段检查 `v` 的符号和稳定性；独立输入段检查双机实际油门和方位。
- `left_r_sign`、`left_v_sign` 用于映射本船左转和左移的测量符号，必须在 P00 中确认。恢复段要求实际执行器到位且船舶进入近静止阈值。
- 稳定窗口必须覆盖完整的实际反馈时间段，窗口外样本只用于覆盖校验，不参与合格判定，最后一次良好样本不能提前结束阶段。
- `/localization/fusion_pose` 或 `/system/chassis_feedback` 缺失、超过 `feedback_max_age_s`、字段无效或阶段超时，序列立即中止、归零并按中断保存。
- `duration_scale` 和 `timeout_floor_s` 仅用于缩短隔离干运行并保留真实通信超时余量，实船分别必须保持 `1.0` 和 `0.0`。执行完成只表示输入序列结束，**不表示充分激励或试验合格**。

事件与人工处置：

- 启动、换段、完成、中止和取消分别写入 `trial_sequence_start`、`trial_sequence_stage_start`、`trial_sequence_complete`、`trial_sequence_abort` 和 `trial_sequence_cancel`，事件包含 run、子段和动作归属；`manifest.json` 的 `source_sha256` 同时记录 `sequence_params.json` 的 SHA-256。
- 自动保存期间禁止启动下一 run；保存失败会保留异常状态，不能把失败当作已保存继续试验。
- 点击“停止并发送零指令”或“结束并保存”会先取消运行中的序列并归零。关闭窗口也先执行控制停止。
- 主动急停会抢占运行中的航次序列；70% 制动阶段仍需人工停止并归零，不会被正常完成自动保存逻辑打断，序列取消事件也不会覆盖急停显示。
- 其他节点正在发布控制话题、已有连续输出、参数卡不一致、控制限幅不足或消息类型缺失时，拒绝启动。启动失败会尝试把本次 run 按 `interrupted` 正常收尾。

`sequence_params.json` 和 `sequence_catalog.py` 当前默认值与 P00 讨论稿一致，仍是干运行示例，不是实船批准参数。实船使用前必须重新标定、核对方向与零偏、设置变化率和最大时限，并完成对应动作的隔离 ROS 测试。

## 4. 在目标 Docker 容器中启动

本机核对到的实际关系如下：

- 容器名：`ubuntu_2004_x86_64_latest_martin`
- 镜像名：`ubuntu_2004_x86_64:latest`
- 容器内 ROS：`/opt/ros/noetic`
- 已确认消息环境：`/home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash`

从仓库根目录执行：

```bash
# 已停止时启动；若正在运行可跳过
docker start ubuntu_2004_x86_64_latest_martin

# 将本工具复制到容器；升级工具前先结束所有采集
docker exec ubuntu_2004_x86_64_latest_martin mkdir -p /home/elane/tools
docker cp control/tools/ros1_trial_ui/. \
  ubuntu_2004_x86_64_latest_martin:/home/elane/tools/ros1_trial_ui

# 打开容器终端
docker exec -it ubuntu_2004_x86_64_latest_martin bash
```

在容器终端中：

```bash
# 若实船 ROS 节点已经运行，沿用现有 ROS_MASTER_URI，不要再启动第二个 roscore
source /opt/ros/noetic/setup.bash
source /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash

# 仅在独立测试、确实没有 ROS Master 时执行：
# roscore &

/home/elane/tools/ros1_trial_ui/run.sh
```

`run.sh` 自动加载 Noetic 和上述工作空间。其他部署环境可在启动前指定实际工作空间：

```bash
export ROS1_SETUP=/path/to/your/devel/setup.bash
/home/elane/tools/ros1_trial_ui/run.sh --ros-master http://127.0.0.1:11311
```

该容器已有 `DISPLAY=:0` 和 X11 套接字挂载，可直接显示 Tk 窗口。若换用其他容器，需自行配置受信任的 X11 转发；不要为了省事使用不受限制的 `xhost +`。

默认输出目录为 `/home/elane/intelligent_shipping_ws/sea_trial_data`，位于该容器已有的宿主机绑定目录中。也可在“试验信息”页修改，或使用：

```bash
/home/elane/tools/ros1_trial_ui/run.sh --output /home/elane/intelligent_shipping_ws/my_trials
```

确保磁盘剩余空间足够。录包使用 LZ4 压缩并在约 4096 MiB 处分卷；不要为了获得小文件而丢弃早期瞬态或末尾恢复段。

## 5. 一次试航的完整操作

### 5.1 出航前

1. 先完成 P00，冻结参数卡、动作边界、保持/结束判据及联合覆盖计划。低/中/较高档和小/中/较大幅未标定前，不能直接作为操纵口令。
2. 填写船舶、载况、推进器、传感器安装、坐标方向、时钟同步等专项记录。界面字段不能替代原始校准证书和附件。
3. 核对 ROS 时间、设备原始时间和 UTC 的关系。工具保留 bag 接收时间和消息 Header，不自动修正时钟。
4. 确认核心话题有真实数据，并选择实际可用的环境、对水速度、执行器状态与故障话题。

### 5.2 建立一次 run

1. 点击“连接 ROS / 刷新话题”，确认状态显示“ROS 已连接”。
2. 在“试验信息”页选择动作编号。`split` 自动锁定，动作说明显示在下方。
3. 填写会话、日期、载况、环境、参数卡版本和记录人，点击“生成”得到 run_id，例如：

   ```text
   20261211_S01_A01_r001
   ```

4. 核对首个 `plan_cell_id`。一个动作涉及多个联合工况时，采集中通过“新建子段”分别关联，不要为了分段改变 split。
5. 在“载况与环境”页填写实际值。排水质量不能直接拿标题中的“1800 吨”代替；未知值留空。
6. 在“ROS 话题”页确认两条核心话题已发布，检查频率和最后接收时间；按需要决定是否勾选 `/control/control_cmd`，然后点击“开始采集”。

只有 `/localization/fusion_pose` 和 `/system/chassis_feedback` 都已发布且类型可识别时才允许启动，`/control/control_cmd` 缺失不再阻止录制。启动成功不代表后续每一帧都完整，结束后的审计仍需检查实际消息计数。

### 5.3 采集中

- 从指令发出前开始记录，保留初态建立、实际执行器动作、船体响应、稳定段和恢复段。
- 点击相应事件按钮。对水过零与对地过零使用不同按钮，不要混记。
- 人工干预、交通干扰、设备异常或越界时先按现场安全规程处置，再记录事件和原因；采集器不提供安全停车功能。
- 一个 run 有多个子段时点击“新建子段”，输入新的 `plan_cell_id`。该操作只写边界事件，不停止 bag，也不创建新 run。
- 重复试验或补采应结束当前 run，再生成新的 `run_id`，继承原动作的 split。不要把同一 run 的切片跨训练、验证和测试集合复用。

### 5.4 停止与审计

1. 在底部选择完成状态：未评估、完成、未达目标、中断或缺测不合格。默认“未评估”，不会自动判合格。
2. 点击“结束并保存”。工具先写 `run_end`，再让 rosbag 正常收尾并计算 SHA-256。此时不要断电或强制杀进程。
3. 等待状态变为“采集已关闭”。若 rosbag 未能收尾，界面会保留任务并提示，不能将 `.active` 文件当作正常完成的 bag。
4. 在容器内执行离线审计：

```bash
source /opt/ros/noetic/setup.bash
source /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash
python3 /home/elane/tools/ros1_trial_ui/audit.py \
  /home/elane/intelligent_shipping_ws/sea_trial_data/20261211_S01_A01_r001
```

审计返回 0 仅表示文件和 run_id 检查通过；返回 2 表示存在完整性错误，返回 1 表示报告路径已存在或调用错误。`training_readiness` 始终为 `not_assessed`，动作达标、时钟同步和参数可辨识性须另行验收。

## 6. 输出文件与追溯关系

```text
数据根目录/
└── 20261211_S01_A01_r001/
    ├── manifest.json            # run、split、环境、子段、话题、状态、SHA-256
    ├── events.jsonl             # 逐行追加并同步落盘的操作员事件
    ├── raw_YYYY-MM-DD-....bag   # 原始 ROS 消息，LZ4，可能有多卷
    ├── rosbag_record.log        # rosbag 自身日志
    └── quality_report.json      # 执行 audit.py 后生成
```

bag 内还包含两个工具话题：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/sea_trial/run_metadata` | `std_msgs/String` | latched JSON，记录完整 run 快照，每个 bag 分卷可重复携带 |
| `/sea_trial/event` | `std_msgs/String` | JSON 事件，含 run_id、segment_id、plan_cell_id、split、主机与 ROS 时间 |

事件示例：

```json
{
  "event": "zero_cross_water",
  "run_id": "20261211_S01_A01_r001",
  "segment_id": "seg002",
  "plan_cell_id": "M01.02",
  "split": "train",
  "host_time_ns": 1790000000000000000,
  "ros_time_ns": 1790000000012345678,
  "note": "示例格式，不是实测数据"
}
```

`manifest.json` 的 `topic_types_at_start`、`source_sha256` 和文件 SHA-256 用于追溯软件、接口和文件版本。SHA-256 用于意外损坏检测，不是防篡改签名。

## 7. 测试

在仓库宿主机运行不依赖 ROS 的单元测试：

```bash
python3 -m unittest control/tools/tests/test_ros1_trial_ui.py -v
```

在目标容器执行真实 ROS + UI 冒烟测试。先将测试脚本复制到与工具目录匹配的位置：

```bash
docker exec ubuntu_2004_x86_64_latest_martin mkdir -p /tmp/ros1_tests
docker cp control/tools/tests/ros1_trial_ui_smoke.py \
  ubuntu_2004_x86_64_latest_martin:/tmp/ros1_tests/

docker exec ubuntu_2004_x86_64_latest_martin /bin/bash -lc '
  source /opt/ros/noetic/setup.bash
  source /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash
  cd /tmp
  python3 /tmp/ros1_tests/ros1_trial_ui_smoke.py
'
```

如需执行全部 66 个参数化动作的干运行，在同一隔离环境中运行：

```bash
python3 /tmp/ros1_tests/ros1_trial_ui_smoke.py --all-sequences
```

该模式使用缩短的稳定窗口和变化率完成全部动作，并逐个验证自动保存和审计；`duration_scale` 和 `timeout_floor_s` 仅用于测试，实船分别必须为 `1.0` 和 `0.0`。

测试自行启动隔离的 roscore 和真实 `elane_msgs` 话题，操作 Tk 界面完成动作选择、P00 映射预览、启动、事件、子段、停止和审计；还验证命令范围、单帧发送、同步控制、独立控制、其他发布节点拒绝、最后 5 帧零指令、取消控制话题后的第二次录制、第三次录制开始后的自动连续输出、第四次录制中的主动急停，以及 66 个参数化动作、完成后自动保存和运行中急停抢占。所有控制消息只发往隔离 ROS Master，不发送给真实推进器。测试信号是接口仿真数据，不是海试数据，也不验证动力学、底层执行器或实船采样质量。

本次已在 `ubuntu_2004_x86_64_latest_martin` 容器内完成验证：

- 27 项单元测试全部通过，覆盖 66 项动作及 42/12/12 集合数量、全部动作的有序流程生成、全部序列阶段的命令与超时校验、全 66 组模拟数据的阶段方向与状态机完成性、P00 数值映射、非负油门与 ±180° 方位角边界、编号校验、未知值、消息字段提取、子段与校验值、同步跟随、独立命令、末尾 5 帧零指令、ROS 订阅者计数、录后联动异常收尾、参数文件校验、序列启动失败收尾、完整稳定窗口、速度不稳超时、反馈超龄、人工取消，以及急停帧数、双机角度门限、超时与反馈中断保护。
- 真实 ROS + UI 全量冒烟测试共完成 72 个 run：4 个基础 run、66 个动作 run、1 个异常自动保存 run 和 1 个运行中急停抢占 run。基础 run 同时录制定位、推进器反馈和控制命令，包含 10 个事件、2 个连续子段；选择 B01 时的流程预览和命令范围检查均通过。
- 第二次 run 取消并完全停止 `/control/control_cmd`，仍能录制两条核心话题并通过审计；清单不包含该话题，也没有将缺少该话题列为错误或警告。
- 第三次 run 验证录后自动输出左右 `22% / 6°`；bag 包含目标命令和末尾 5 帧零指令，联动启动/停止事件及审计均通过。
- 第四次 run 验证主动急停：至少 5 帧原方位零油门后转入 `0% / +180°`，左右实际角度 `151° / -160°` 时进入 `70% / +180°`，最后发送 5 帧全零；顺序事件和审计均通过。
- A01、A02、A03 分别验证 `0→10→0`、`0→35→0`、`10→35→10→0` 的双机同步目标平台顺序，并覆盖 50%/s 测试斜坡下的中间命令；阶段事件、最终 5 帧全零和审计均通过。
- A04—G06 全部 63 个扩展动作均完成对应左右机序列，按动作类型验证直航、转向、换向、独立输入、横移和小角扫描，正常完成后自动关闭并保存为未评估，下一 run 均由测试显式启动，审计全部通过。
- 异常初态用例验证序列中止、归零并自动保存为 `interrupted`；另一次 A03 在运行中被主动急停抢占，确认原序列进入 `cancelled`、急停到达 70% 阶段，取消事件不覆盖急停显示，顺序事件和审计通过。
- 单帧按钮验证左右均为 `20% / 8°`，等待期间没有额外帧；同步命令左右均为 `25% / 12°`；独立命令验证左机 `35% / -15°`、右机 `25% / 30°`。检测到另一个 `rostopic` 发布节点时按预期拒绝输出。
- `/sea_trial/event` 与 `/sea_trial/run_metadata` 均在 bag 内，`integrity_errors=[]`；未发布的可选话题按预期仅产生警告。
- 实际结果见 [audit_result.json](images/audit_result.json)。该结果证明软件采集链路通过，不证明任何实船试验已完成或合格。

如需重新生成界面截图，可在容器安装 ImageMagick 后给测试脚本增加 `--images /tmp/ros1_images`；不加该参数时截图不是测试依赖。

### 7.1 66 组模拟数据人工测试（独立启动）

在已配置 ROS1 Noetic、`elane_msgs` 和 Tkinter 的环境中运行：

```bash
cd control/tools/ros1_trial_ui
./simulate.sh --output /tmp/ros1_trial_sim_runs
```

脚本会启动隔离 ROS Master、20 Hz 模拟话题和真实 Tk 采集 UI。`simulated_topics.py` 提供 A01—G06 共 66 组数据，直接复用正式动作目录与序列生成器，共覆盖 1590 个阶段。模拟器订阅 `/sea_trial/run_metadata` 和 `/sea_trial/event`，随当前动作与阶段生成 `/localization/fusion_pose`、`/system/chassis_feedback`，同时回读 `/control/control_cmd` 形成界面可见的指令—反馈闭环。

人工测试步骤：

1. 填写记录人，选择需要测试的动作。
2. 在“控制输出”页勾选“开始采集后执行所选航次序列”，开始采集并确认。
3. 检查状态卡片、三幅曲线、话题频率、逐段命令和自动保存。
4. 保存后选择下一动作；重复序号自动增加，每个动作生成独立 run。

测试专用参数位于 `sequence_params_sim.json`，版本为 `P00_SIM_V1`，窗口和变化率适合快速目视检查。启动脚本默认创建独立 ROS Master；连接已有 Master 必须同时显式传入 `--ros-master` 与 `--allow-existing-master`，仅限隔离测试环境。

全部 66 个动作的真实 ROS + Tk 自动回归使用 `control/tools/tests/simulated_topics_ui_smoke.py --all`；不带 `--all` 时测试 A01、B01、D02、E01、F01、G01 六个代表动作。运行前需先启动模拟话题，并设置相同的 `ROS_MASTER_URI` 与 `SIM_UI_OUTPUT`。

### 7.2 离线交互动画

在本地用浏览器打开 [animation/index.html](animation/index.html)，保留同目录的脚本和样式。页面仅在浏览器内生成模拟数据，不启用 ROS、不发布指令、不写 rosbag。要联调实际采集 UI、动画与 rosbag，请使用第 7.3 节的 `bridge.sh`。

![离线试航动画与双机控制](images/08_offline_animation.png)

1. 页面预先模拟了 26 秒的起航和左转。点击重置可从原点静止起步。拖动左机油门和方位角，关闭“双机同步”后可单独调节右机。数字框为目标值，指针和转速为模拟反馈。
2. 选择 B03 后点击“演示”，观察直航、左转、回中和恢复。也可以试 D01 倒航、E05 差速或 F03 顺时针回转。演示从当前船态开始，中止或结束后双机目标归零。可暂停、单帧前进 0.05 秒或使用 0.5～10 倍速。拖动画布平移，滚轮缩放，定位键恢复跟随。
3. 点击“开始采集”，在关注的时刻点“标记”，最后点“停止采集”并导出 CSV。每次最多记录 30 分钟仿真时间。暂停不增加帧数。重置保留最近一次已停止的采集，刷新或关闭页面会丢失内存记录。

| 采集台数据 | 离线动画与 CSV |
|---|---|
| `/localization/fusion_pose` | 20 Hz。ENU 位置 `x_m/y_m`、船体速度 `u_mps/v_mps`、`yaw_rad/r_radps`。正东为 0°，逆时针为正。界面将角度和角速度换算成度和度每秒 |
| `/system/chassis_feedback` | 20 Hz。左右机油门、方位角、转速与定位放在同一行 |
| `/control/control_cmd` | 可选的 10 Hz 指令，列名带 `cmd_` 前缀，两个指令采样之间留空。取消勾选后省略对应列 |
| `/sea_trial/run_metadata`、`/sea_trial/event` | 仅保留演示所需的 `run_id/action_id/stage` 和事件。事件单独成行，含仿真时钟 `t_s` 和船位。筛选 `event` 为空的行可得到连续采样 |

原 `simulated_topics.py` 主要根据左机油门和当前阶段生成反馈，便于测试序列判定。动画采用双机推力分解、差速转艏与一阶惯性，便于观察手动操作。动作顺序和目标值来自 `build_trial_sequence` 与 `sequence_params_sim.json`。每阶段展示时长取仿真参数卡最短时长的 12 倍，至少 4 秒，不执行实船的稳定窗口和超时判定。船形、海图、运动响应均为示意，不能用于实船标定或模型训练。

动作目录或仿真参数更改后，在仓库根目录运行第一条命令更新内置数据。第二条命令可将页面和资源打包成一个可单独复制的 HTML 文件。后两条分别验证动作目录同步和浏览器运动、采集逻辑，后者需要 Node.js 18 或更高版本。

```bash
python3 control/tools/ros1_trial_ui/animation/build_plans.py
python3 control/tools/ros1_trial_ui/animation/build_plans.py --standalone control/out/ros1_trial_animation.html
python3 control/tools/tests/test_animation_plans.py
node --test control/tools/tests/test_trial_animation.js
```

### 7.3 ROS1 动画闭环仿真

在 Linux 宿主机的仓库根目录运行以下命令。需要 Docker 权限、可访问容器私网 IP，且容器已配置图形显示。启动器使用已有的 `ubuntu_2004_x86_64_latest_martin` 容器，必要时启动它。程序复制到随机临时目录，退出后清理程序并保留模拟采集目录。原有部署目录不变。

```bash
./control/tools/ros1_trial_ui/bridge.sh --docker
```

1. 等待带“隔离仿真”标题的 Tk 采集台自动连接。浏览器应显示“ROS1 闭环仿真”和“已连接”。若浏览器未自动打开，复制终端的完整 `BRIDGE_URL`。每次启动地址会变化。
2. 在“试验信息”填写记录人，选择 B03，保留仿真参数卡 `P00_SIM_V1`。本模式的默认会话为 `SIM_BRIDGE`，只勾选定位、推进器反馈和控制话题，事件与元数据自动记录。在“控制输出”勾选“开始采集后执行所选航次序列”，点击“开始采集”并确认。也可以直接使用手动输出测试双机同步、差速与归零。
3. 观察航次编号、阶段、指令、实际反馈及转艏角速度。采集中在 Tk 标记事件，浏览器会在航迹上标出位置。B03 经直航、左转、回中和恢复后自动归零并保存。正常完成仅表示序列结束，覆盖状态保留“未评估”。
4. 在终端打印的模拟采集目录中查看 bag、清单和事件。Docker 默认保存在容器内 `/home/elane/intelligent_shipping_ws/sea_trial_sim_runs/<启动时间>/`，也可用 `--output` 指定容器内绝对路径。结束采集后关闭 Tk 即可退出。关掉网页不会停止采集或仿真。

![B03 左转时的 ROS1 实时反馈与记录状态](images/09_ros_bridge.png)

| 链路 | 闭环模式下的作用 |
|---|---|
| `/control/control_cmd` | Tk 按用户操作发布 `elane_msgs/ControlCmd`，连续输出频率 10 Hz。桥接程序读取双机油门和方位角 |
| `/localization/fusion_pose` | 桥接程序以 20 Hz 发布 `elane_msgs/FusionPoseStamped`，包含 ENU 位置、艏向、船体速度和转艏角速度 |
| `/system/chassis_feedback` | 以相同时间戳发布 `elane_msgs/ThrusterFeedback`，含目标值、实际油门、角度及转速。采集台依反馈和稳定窗口判定换段 |
| `/sea_trial/run_metadata`、`/sea_trial/event` | 桥接程序读取航次、子段、阶段及标记，用于网页显示。运动由控制指令和船体状态决定 |
| HTTP / WebSocket | 浏览器只接收状态帧，可缩放、平移、跟随和查看航迹。网页帧数为桥接程序的累计计数，包内帧数以 `audit.py` 为准 |

仿真始终创建独立的本机 ROS Master，忽略外部 `ROS_MASTER_URI`。指令缺失超过 0.5 秒或格式无效时，模拟双机目标归零，实际反馈按变化率回落。定位或推进器反馈超过 0.5 秒未更新时网页标记失效。网页失联后冻结画面并自动重连。浏览器没有发令接口，控制权保留在 Tk。船体响应采用加速的平面三自由度示意模型，参数未经实船标定，数据仅供软件联调。

默认演示用 `ALL66_BRIDGE_V1`，在仿真配置副本中将时长比例设为 0.05、最短超时设为 5 秒。附加 `--fast` 可使用原 `sequence_params_sim.json`。支持 `--no-browser` 仅打印地址，或 `--no-ui` 由外部测试客户端接入。Docker 模式仅运行隔离仿真，网页监听容器私网，勿将临时链接公开或转发到公网。

**本机运行与只读监视**

已有 ROS1 Noetic 的机器上可省略 `--docker`，需要 `rospy`、`elane_msgs`、`rosbag`、Tk、Autobahn 和 Twisted，目标容器已包含这些依赖。其他工作空间可用 `ROS1_SETUP` 指向其 `devel/setup.bash`。以下命令任选其一。

```bash
./control/tools/ros1_trial_ui/bridge.sh --output /tmp/ros1_sim_runs
./control/tools/ros1_trial_ui/bridge.sh --monitor
```

`--monitor` 使用当前 `ROS_MASTER_URI`，仅订阅上述五个话题，不启动 Tk、船体模型或新 Master，不发布业务话题。网页默认监听 `127.0.0.1`。建议在录包前启动监视，以便收到未锁存的航次事件。使用 Ctrl+C 退出。

**复现端到端测试**

在同一容器或同一 ROS 环境中，先于仓库根目录执行 `./control/tools/ros1_trial_ui/bridge.sh --no-ui --no-browser`，保持运行。另开终端，加载相同 ROS 环境，将第一终端打印的 `ROS_MASTER_URI`、`BRIDGE_URL`、`BRIDGE_CONFIG` 三行赋值复制过来后执行以下命令。测试检查独立仿真身份，再由 Tk 发送控制、启动航次并回读 WebSocket 与 rosbag。

```bash
export ROS_MASTER_URI BRIDGE_URL BRIDGE_CONFIG ROS_HOSTNAME=127.0.0.1
unset ROS_IP
export SIM_UI_OUTPUT="$(mktemp -d)"
python3 control/tools/tests/ros1_bridge_smoke.py --actions B03 A08 F01 F03 D01
```

要回归 A01 至 G06 的全部 66 个动作，可以在第一终端为桥接程序加上 `--fast`。第二终端使用新的输出目录，执行如下命令。隐藏 Tk 窗口时仍需要图形显示环境。P00 是参数卡与人工校验入口，单独进行手动测试。

```bash
export SIM_UI_OUTPUT="$(mktemp -d)"
python3 control/tools/tests/ros1_bridge_smoke.py --all --hide-window
```

每个动作都会保存独立的 rosbag、`manifest.json`、`events.jsonl` 和 `quality_report.json`。测试逐项核对阶段顺序、事件、WebSocket 与录包中的指令反馈、船体运动、末尾五帧归零和文件校验值。程序在最后一个 `.bag.active` 完成重命名后才生成录包清单，超时会报错并保留现场。测试通过只说明仿真与采集流程正常。

## 8. 常见问题

**无法连接 ROS Master**：确认实船节点已运行，`ROS_MASTER_URI` 指向正确地址；独立测试可先启动 `roscore`。不要在实船已有 Master 时再启动第二个。

**手动输出提示存在其他发布节点**：不要绕过该保护或多个节点同时发令。先用 `rosnode info <节点名>` 查明自动驾驶或手柄控制源，按现场规程停车和接管；确认后再启用。仅停止界面显示并不等于原节点已经停止发布。

**核心话题显示“未发布”**：检查发布节点、话题拼写与网络。只有话题名但缺少对应工作空间消息定义时，应 source 提供该消息的 `devel/setup.bash` 或通过 `ROS1_SETUP` 指定。

**界面无法显示**：沿用目标容器的 `DISPLAY=:0` 与 X11 挂载，在宿主机图形会话中执行；检查 `xdpyinfo -display :0` 是否可访问。

**启动时报目录已存在**：这是防覆盖保护。增加重复序号并重新生成 run_id，不要删除原始试验目录。

**可选话题没有消息**：先核对该船是否实际发布。若该量属于目标试验必需观测量，应保留缺口并安排补采，不能把其他值或 0 当作替代测量。

**存在 `.bag.active`**：说明 rosbag 未正常收尾。保留原文件和日志，先将该 run 标为中断/未评估；需要恢复时在副本上按 ROS 官方工具处理，不要覆盖原件或直接标为完成。

**界面中曲线与实际单位不一致**：曲线仅对已知 `elane_msgs` 字段做显示换算；bag 不做单位转换。其他消息类型只录制，不在状态卡片中解释。坐标、单位、正负号与安装偏置仍须按 P00 核对。

## 9. 文件清单

```text
control/tools/ros1_trial_ui/
├── app.py            # Tkinter 界面
├── flow_preview.py   # 动作流程生成与 P00 数值映射校验
├── trial_sequence.py # 通用稳定判据、变化率、执行与取消
├── sequence_catalog.py # A04—G06 全动作阶段定义
├── sequence_params.json # 航次序列参数卡与阶段时限
├── emergency_stop.py # 主动急停状态机、角度门限与反馈保护
├── command_control.py # ControlCmd 校验、同步跟随、连续发布与归零
├── ros_backend.py    # 采集订阅、事件、rosbag 与控制源检查
├── trial_plan.py     # P00 + 66 项目录、编号及输入校验
├── archive.py        # manifest、events.jsonl 与校验值
├── audit.py          # bag/核心话题/run_id 审计
├── run.sh            # Noetic 与工作空间启动入口
├── simulate.sh       # 66 组模拟数据与 UI 一键启动
├── simulated_topics.py # 20 Hz 定位与推进器模拟反馈
├── sequence_params_sim.json # 人工测试专用短时参数卡
├── bridge.sh         # ROS1 动画桥接入口
├── bridge_docker.py  # 宿主机启动容器内隔离仿真
├── ros1_bridge.py    # ROS 订阅、模拟发布、网页和 WebSocket
├── bridge_state.py   # 状态帧、消息映射及超时处理
├── bridge_dynamics.py # 双推进器和船体运动
├── bridge_ui.py      # 隔离仿真用 Tk 启动与收尾
├── animation/        # 离线交互动画、ROS1 联动和动作目录生成脚本
├── 测试与使用指南.md # 图文部署、操作与全量测试指南
└── README.md         # 本说明
```
