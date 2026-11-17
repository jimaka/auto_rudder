# 实船通用遥测采集工具

适用于 MMG / 残差模型的数据准备。Python 3.9+ 标准库，无额外 Python 依赖。当前实现 **UDP JSON、协议事件 JSONL 回放、模拟数据、人工事件标记、采集完整性检查**。不驱动舵机或发动机；尚未实现串口 NMEA、NMEA 2000 / CAN 解码或厂商 ECU 驱动。

建模与海试步骤见[MMG 深度学习残差修正与实船采集方案](../../../docs/mmg_vis_accuracy_research/MMG深度学习残差修正与实船采集方案.md)。

## 1. 本机演示

在仓库根目录运行，输出目录必须不存在：

```bash
python3 control/tools/sea_trial/collect.py --demo \
  --metadata control/tools/sea_trial/session.example.json \
  --duration 5 --rate 20 --out /tmp/mmg_demo_trial_01
python3 control/tools/sea_trial/audit.py /tmp/mmg_demo_trial_01 \
  --out /tmp/mmg_demo_trial_01/quality_report.json
```

demo 仅生成接口测试信号，不是船舶动力学仿真。`mode=demo`、`quality=synthetic` 会被保留。审计成功表示文件完整，不代表数据可训练。

## 2. 实船记录

先复制并填写 [session.example.json](session.example.json)，记录船型、质量、载荷、原点、传感器安装、允许工况、时钟与校准信息。不要把未知值填成 0。`sync_status=verified` 必须填写 `evidence` 和 `max_error_ns`；这是人工校准声明，脚本不能验证其真实性。

```bash
cp control/tools/sea_trial/session.example.json /tmp/boat_trial.json
# 填写 /tmp/boat_trial.json 后启动。默认仅接受本机适配器报文。
python3 control/tools/sea_trial/collect.py --udp 127.0.0.1:17771 \
  --metadata /tmp/boat_trial.json --duration 3600 \
  --out /tmp/boat_trial_001
```

传感器网关在其他计算机时，将绑定地址改为采集机对应的局域网 IPv4 地址，并在网关配置该地址和端口。UDP 无重传、无鉴权；应使用受控船载采集网络。默认单次记录 60 秒，实船请显式指定时长。`Ctrl+C` / `SIGTERM` 会同步落盘并标记 `interrupted`，离线复核后选取完整航段；不伪装为正常结束。

另一个终端标记航段：

```bash
python3 control/tools/sea_trial/mark.py --to 127.0.0.1:17771 "leg_03_start:稳定直航"
python3 control/tools/sea_trial/mark.py --to 127.0.0.1:17771 "leg_03_end:载荷不变"
```

标记时间是操作员计算机时钟；不是传感器采样时间。标记通过 UDP 发送且无回执，需要在日志中确认。操舵与试验执行由现场人员按船舶批准工况进行，采集脚本不产生机动指令。

## 3. 网关报文契约

每个 UDP 数据报 **恰好一个 UTF-8 JSON 对象**；不能发送 JSON 数组、NMEA 字符串或多个 JSON 行。每个 `source_id` 表示一个独立有序流，`seq` 每条递增 1；重启或计数回绕后更换实例后缀，例如 `ahrs.boot02`。所有字段见 [protocol.py](protocol.py) 的 `FIELDS`。

```json
{
  "schema_version": 1,
  "kind": "observation",
  "source_id": "ahrs.boot01",
  "clock_id": "gnss_utc",
  "seq": 1,
  "source_time_ns": 1793059200000000000,
  "quality": [],
  "values": {
    "heading_true_rad": 1.5707963267948966,
    "r_radps": 0.01,
    "roll_rad": 0.02,
    "pitch_rad": 0.03
  }
}
```

时间戳只是格式示例，不应复制为实时样本时间。设备无采样时间时填写 `source_time_ns: null`，无序号时填写 `seq: null`，脚本会标记缺失。`clock_id` 对应元数据中的时钟定义；不要将设备启动计时伪装为 UTC。协议使用有符号 64 位非负整数范围，JavaScript 网关对纳秒整数应采用能无损序列化整数的实现，避免普通 Number 舍入。

同一对象中的 `values` 必须来自同一采样时刻。GNSS、IMU、舵角、转速应各自发报；不同时间不能用旧值凑成一行。未知、无效量直接省略并提供 `quality`，不要用 0、字符串、NaN、Infinity 替代。至少需要一个已知数值字段。重复 JSON 键、未知字段、错误类型被拒绝并原样留存。

单位约定：速度 m/s、角度 rad、角速度 rad/s、轴转速 rev/s；经纬度 deg 是明确的例外。节乘 `1852/3600`；度乘 `π/180`；RPM 除 60。`r_radps` 是船体系 z 轴角速度，不一定等于大横倾时的航向角导数。`specific_force_*` 是传感器比力，不能直接作为 MMG 速度导数。`shaft_*_rps` 是桨轴转速，发动机转速需要按真实传动比转换。全部方向、安装与舵角正号必须在元数据标定。

`quality` 使用短标识，如 `gnss_invalid`、`sensor_saturated`、`synthetic`。空列表仅表示网关未上报错误，不等于质量合格。原始厂商质量状态须由适配器转换并保留在独立厂商原始日志；此工具只保留**接收到的 JSON 字节**，不声称保留未送来的总线帧。

## 4. 文件与质量检查

每个会话目录包含：

- `manifest.json`：模式、元数据、脚本哈希、字段单位、开始/结束状态、计数、分块 SHA-256。
- `records_000001.jsonl` 等：每个报文一条记录，包含 `raw_base64`、解析事件、质量标记、来源地址、主机 UTC / 单调接收时间、解析错误。
- `quality_report.json`：由审计命令另行生成，包含字段覆盖、来源频率、间隔和质量计数。

默认每 10,000 条轮转、每 1 秒 flush + fsync；正常退出会强制落盘。强制断电仍可能损失最近未同步数据，目录元数据和存储设备缓存也影响恢复，不保证绝对零丢失。会话保持 `running` 或缺哈希时必须视作未完整收尾；原始分块仍可供恢复分析。SHA-256 用于意外损坏检测，不是防篡改签名。

```bash
python3 control/tools/sea_trial/audit.py /tmp/boat_trial_001 \
  --out /tmp/boat_trial_001/quality_report.json
# 若用于采集管线 CI，可进一步要求任何质量标记均导致非零退出。
python3 control/tools/sea_trial/audit.py /tmp/boat_trial_001 --require-clean
```

序号缺口可能源于丢包、乱序、网关重启，不能将其总和直接当作最终丢包率。时间频率只是诊断，不是同步证明。脚本不插值、不估计水流、不计算导数，也不自动宣告样本可训练。时钟对齐、杆臂修正和训练分组是下一阶段工作。

退出码：采集器 0＝正常结束且没有格式错误；2＝无报文或有无效报文；1＝运行/存储错误；130 / 143＝SIGINT / SIGTERM。即使退出 0，也可能存在质量标记。审计 0＝文件完整（非训练许可）；2＝完整性失败，或 `--require-clean` 下存在质量标记；1＝无法审计或报告路径已存在。已有采集目录和报告文件均拒绝覆盖。

## 5. 离线回放与验证

`--replay` 接受网关原始事件 JSONL，不接受采集器外层 records 文件；保留源时间但按读取速度回放，主机接收时间是回放时刻。它用于协议复查，不用于延迟测量。输入需要来自本地受控文件，默认 60 秒处理时限，若 `stop_reason=duration` 应延长时限重新回放完整文件。

```bash
python3 control/tools/sea_trial/collect.py --replay gateway_events.jsonl \
  --metadata /tmp/boat_trial.json --duration 600 --out /tmp/boat_replay_001
python3 -m unittest discover -s control/tools/tests -p test_sea_trial_collection.py -v
```

回环 UDP 测试需要操作系统允许创建本地 socket。测试覆盖错误数值/时间戳、重复键、原始字节留存、序号异常、分块哈希、覆盖保护、演示/回放，以及 UDP + SIGTERM 收尾。不代表船载长时吞吐、设备时钟或接口驱动已通过实船验证。
