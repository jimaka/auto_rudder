# ROS1 试航数据采集台使用说明

> 文档版本：V1.3<br>
> 适用软件：ROS1 试航数据采集台（含动作流程预览、双推进器独立/同步、连续/单帧控制与可选录后联动）<br>
> 运行环境：Ubuntu 20.04 x86_64、ROS Noetic、Python 3.8/Tkinter<br>
> 离线阅读：[PDF 版使用说明](../../../pdf_output/control_tools_ros1_trial_ui_README.pdf)

依据《1800吨散货船_航行数据采集动作表_建模补全版_V2.1》实现。适用于双全回转推进器船舶的水平面三自由度运动数据采集，运行环境为 **Ubuntu 20.04 x86_64 + ROS1 Noetic + Python 3.8/Tkinter**。

## 快速操作入口

**只采集数据：** 启动 `run.sh` → 连接 ROS → 填写试验信息并选择话题 → 开始采集 → 标记事件/子段 → 结束并保存 → 执行 `audit.py`。

**发送一帧控制命令：** 进入“控制输出”→ 取得唯一控制权并核对限幅 → 选择同步或独立模式 → 设置左右命令 → 点击“发送一次控制命令”并确认。单帧发送不会自动归零，需要停止时点击“停止并发送零指令”。

**连续控制：** 点击“启用手动输出”后以 10 Hz 发布；调整命令会实时生效；点击“停用手动输出并归零”结束。详细步骤和安全前提见第 3 节。

> 采集功能只订阅话题并录制 rosbag；试验元数据与事件使用独立话题。“控制输出”页可在用户明确确认后，向 `/control/control_cmd` 持续（10 Hz）或单帧发布 `elane_msgs/ControlCmd`，**默认禁用**。可选的录后联动会在 rosbag 就绪后发布控制页当前命令。手动控制与录后联动均不是自动机动序列，现场必须具备独立应急停车措施，并按已批准、已标定的试验方案执行。

## 1. 功能与采集内容

- 内置 P00 与 A01—G06 共 66 个正式试验条目；自动固定 `calibration/train/val/test` 归属。
- 自动生成 `日期_会话_动作编号_重复序号` 形式的 `run_id`，已有目录拒绝覆盖。
- 每条 run 保存 `segment_id / plan_cell_id / split`、参数卡版本、会话、载况、环境、记录人等信息。
- 支持不中断录包地新建子段，子段继承同一 `run_id` 和 `split`。
- 支持初态、指令变化、反向、对水/对地过零、稳定、恢复、人工干预和异常终止等事件。
- 实时显示位置、艏向、`u/v/r`、左右推进器油门/方位/转速及最近 120 秒曲线。
- 双推进器手动输出：左右独立控制，或左机主控、右机同步跟随；油门范围 0—100%，方位角范围 -180°～+180°，支持软件限幅和连续零指令停止。
- 动作流程预览：选择试验编号后显示对应油门/推进与舵角/方位变化步骤，可选填写 P00 数值映射；预览本身不发令。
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
- 可选的 P00 数值映射，包括前进低/中/较高档、倒航档以及小/中/较大幅角。低档默认显示 0—20%，中档默认显示 20—70%，较高档默认显示 70—100%；填写具体预览值时必须位于对应区间内。倒航档和角度等未定义项留空时显示 `P00` 占位，所有映射仅替换当前预览。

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
6. 该选项只联动控制页当前设定，不根据 A01—G06 自动生成动作序列。动作时序、变化率和换向路径必须按已批准且已标定的试验方案执行。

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

测试自行启动隔离的 roscore 和真实 `elane_msgs` 话题，操作 Tk 界面完成动作选择、P00 映射预览、启动、事件、子段、停止和审计；还验证命令范围、单帧发送、同步控制、独立控制、其他发布节点拒绝、最后 5 帧零指令、取消控制话题后的第二次录制，以及第三次录制开始后的自动连续输出。所有控制消息只发往隔离 ROS Master，不发送给真实推进器。测试信号是接口仿真数据，不是海试数据，也不验证动力学、底层执行器或实船采样质量。

本次已在 `ubuntu_2004_x86_64_latest_martin` 容器内完成验证：

- 13 项单元测试全部通过，覆盖 66 项动作及 42/12/12 集合数量、全部动作的有序流程生成、P00 数值映射、非负油门与 ±180° 方位角边界、编号校验、未知值、消息字段提取、子段与校验值、同步跟随、独立命令、末尾 5 帧零指令、ROS 订阅者计数，以及录后联动异常收尾。
- 真实 ROS + UI 冒烟测试通过：选择 B01 后显示低档 `0—20%`、左转中幅 `30°` 等流程；默认录制 `/localization/fusion_pose` 98 帧、`/system/chassis_feedback` 97 帧、`/control/control_cmd` 15 帧，10 个事件、2 个连续子段。
- 第二次 run 取消并完全停止 `/control/control_cmd`，仍成功录制定位 8 帧、反馈 6 帧并通过审计；清单不包含该话题，也没有将缺少该话题列为错误或警告。
- 第三次 run 验证录后自动输出左右 `22% / 6°`；bag 包含目标命令和末尾 5 帧零指令，共 6 帧控制消息，联动启动/停止事件及审计均通过。
- 单帧按钮验证左右均为 `20% / 8°`，等待期间没有额外帧；同步命令左右均为 `25% / 12°`；独立命令验证左机 `35% / -15°`、右机 `25% / 30°`。检测到另一个 `rostopic` 发布节点时按预期拒绝输出。
- `/sea_trial/event` 与 `/sea_trial/run_metadata` 均在 bag 内，`integrity_errors=[]`；未发布的可选话题按预期仅产生警告。
- 实际结果见 [audit_result.json](images/audit_result.json)。该结果证明软件采集链路通过，不证明任何实船试验已完成或合格。

如需重新生成界面截图，可在容器安装 ImageMagick 后给测试脚本增加 `--images /tmp/ros1_images`；不加该参数时截图不是测试依赖。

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
├── command_control.py # ControlCmd 校验、同步跟随、连续发布与归零
├── ros_backend.py    # 采集订阅、事件、rosbag 与控制源检查
├── trial_plan.py     # P00 + 66 项目录、编号及输入校验
├── archive.py        # manifest、events.jsonl 与校验值
├── audit.py          # bag/核心话题/run_id 审计
├── run.sh            # Noetic 与工作空间启动入口
└── README.md         # 本说明
```
