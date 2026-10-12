# 自动舵调试界面 使用说明

> **文件**：`control/ui/debug_ui.html`
> **类型**：单文件 Web 应用（HTML + CSS + JS，无第三方依赖）
> **运行方式**：浏览器直接打开即可

---

## 1. 概述

调试界面根据 `control/include/` 下的 C 控制算法头文件参数编写，提供：

- **参数在线编辑**：PD、增益调度、辨识器、自动优化全部参数
- **实时曲线**：航向、舵角、误差/转向率三路 Canvas 绘图
- **状态显示**：航向/舵角/误差/船速/海况/模式/K̂/T̂/J/ζ̂/ω̂n
- **机动触发**：Williamson / U-Turn / Zigzag / Circles / Cloverleaf / Search 一键启动
- **自动优化控制**：启用/禁用/ESC 一步/回退基线
- **参数存储**：保存/加载，含版本号与 CRC
- **双模式运行**：内置仿真器（独立运行）/ WebSocket 对接真实 ECU

---

## 2. 界面布局

```
┌─────────────────────────────────────────────────────────────┐
│ 顶栏：模式 / 航向目标 / 仿真启停 / ECU 连接 / 状态灯          │
├──────────┬──────────────────────────┬──────────────────────────┤
│ 左：参数  │ 中：三路实时曲线          │ 右：状态 + 机动 + 优化    │
│ (4 标签) │  航向 / 舵角 / 误差       │  + 参数存储               │
├──────────┴──────────────────────────┴──────────────────────────┤
│ 底部：日志                                                     │
└─────────────────────────────────────────────────────────────┘
```

### 左侧参数面板（4 个标签）

| 标签 | 对应 C 模块 | 参数 |
|------|-------------|------|
| **PD** | `pd_controller.h` | Kp, Kd, dMax, ddMax, deadzone, tau, quant, dt |
| **调度** | `gain_schedule.h` | 调度表（船速/海况 → Kp/Kd），可增删行 |
| **辨识** | `nomoto_identifier.h` | λ, 拍间隔, δ激励, r激励, dr激励, P0 |
| **优化** | `auto_tuner.h` | ζ, ωn, ESC 参数, 性能权重, 安全约束 |

### 中部曲线区

| 曲线 | 内容 | 量程 |
|------|------|------|
| 航向 | 蓝=实际航向 / 红=目标航向 | ±180° |
| 舵角 | 绿=指令舵角 / 黄=实际舵角 | ±35° |
| 误差/率 | 紫=航向误差 / 青=转向率 | ±20 |

### 右侧状态与控制

- **实时状态**：8 项关键指标
- **机动触发**：7 个预置机动 + 停止
- **自动优化**：K̂/T̂/J/ζ̂/ω̂n/激励 + 启用/禁用/ESC/回退
- **参数存储**：版本/CRC/时间戳 + 保存/加载

---

## 3. 快速开始

### 3.1 独立运行（内置仿真器）

1. 浏览器打开 `debug_ui.html`
2. 顶部点击 **"启动"** 按钮，仿真器以 50 Hz 运行
3. 在 **"航向目标°"** 输入 90，点击 **"应用"**
4. 观察航向曲线跟踪至 90°
5. 调整左侧 PD 参数，点击 **"应用 PD 参数"** 观察响应变化

### 3.2 对接真实 ECU（WebSocket）

1. ECU 端实现 WebSocket 服务端（默认 `ws://localhost:8080`）
2. 顶栏输入 ECU 地址，点击 **"连接 ECU"**
3. 连接成功后状态灯变绿
4. ECU 按 JSON 协议上报传感器数据，UI 刷新状态与曲线；控制周期由 ECU 自行执行

点击连接时会立即停止离线仿真，连接中和监控期间不能启动本地控制循环。断开后保持停止，点击“启动”才重新从零航向、零舵角开始离线仿真，并清除上一阶段曲线与控制历史。

| 顶栏来源状态 | 数据与操作 |
|---|---|
| 离线仿真已停止 | 无周期计算；可显式启动仿真或连接 ECU |
| 离线仿真运行中 | 本地船模产生数据，不发送周期舵令 |
| 正在连接 ECU | 仿真已停止，等待连接成功 |
| ECU 遥测监控 | 仅消费设备遥测；参数编辑仍可主动下发 |

---

## 4. WebSocket 协议

### 4.1 UI → ECU（主动配置）

UI 通过第 4.3 节的 `set_params` 下发用户主动配置。本地仿真不发送 `type=cmd` 周期舵令，连接 ECU 也不会运行浏览器控制算法。

### 4.2 ECU → UI（传感器上报）

```json
{
  "type": "sensor",
  "sensor": {
    "headingDeg": 128.4,
    "rateDegS": 0.5,
    "rudderDeg": 3.2,
    "speedKn": 12.3,
    "seaState": 1
  }
}
```

### 4.3 参数下发（UI → ECU）

应用参数时（PD/调度/辨识/优化/存储/模式）会自动通过 WebSocket 下发，消息格式：

```json
{
  "type": "set_params",
  "scope": "pd",
  "ts": 1722146400,
  "pd": { "Kp": 1.5, "Kd": 0.6, "dMax": 35, "ddMax": 10,
          "deadzone": 0.3, "tau": 0.2, "quant": 0.1, "dt": 0.02 }
}
```

| scope | 字段 | 说明 |
|-------|------|------|
| `pd` | pd | PD 控制器全部参数 |
| `sched` | sched | 增益调度表（数组） |
| `id` | id | 辨识器参数 |
| `tuner` | tuner | 自动优化参数 |
| `store` | store | 参数存储集（含 version/crc） |
| `mode` | mode, headingRef | 模式与航向目标 |

实时滑块拖动 Kp/Kd/航向目标时也会触发下发（仅当 ECU 已连接）。

### 4.4 ECU → UI（参数确认）

ECU 收到参数后回复确认：

```json
{ "type": "params_ack", "scope": "pd", "version": 13, "accepted": true }
```

`accepted=false` 显示为拒绝；不带 `accepted` 的旧版 ACK 继续按确认处理。已关闭连接的迟到 ACK、遥测及断连通知不会改变当前连接。

### 4.5 ECU → UI（故障上报）

```json
{ "type": "status", "faults": ["E001"] }
```

---

## 5. 与 C 代码的参数映射

| UI 参数 | C 字段 | C 默认值 |
|---------|--------|----------|
| Kp | `pd_controller_params_t.Kp` | 1.0 |
| Kd | `pd_controller_params_t.Kd` | 0.5 |
| 舵角限幅 | `pd_controller_params_t.dMax` | 35 |
| 舵速限幅 | `pd_controller_params_t.ddMax` | 10 |
| 死区 | `pd_controller_params_t.deadzone` | 0.3 |
| 滤波τ | `pd_controller_params_t.tau` | 0.2 |
| 量化 | `pd_controller_params_t.quant` | 0.1 |
| 周期 | `pd_controller_params_t.dt` | 0.02 |
| 遗忘因子λ | `nomoto_identifier_params_t.lambda` | 0.98 |
| 拍间隔 | `nomoto_identifier_params_t.beat_sec` | 1.0 |
| δ激励 | `nomoto_identifier_params_t.delta_min` | 3 |
| r激励 | `nomoto_identifier_params_t.r_min` | 0.5 |
| dr激励 | `nomoto_identifier_params_t.dr_min` | 0.2 |
| P0 | `nomoto_identifier_params_t.p0` | 1.0 |
| ζ目标 | `auto_tuner_params_t.zeta` | 0.85 |
| ωn | `auto_tuner_params_t.wn` | 0.20 |
| ESC 扰动幅 | `auto_tuner_params_t.escAmp` | 0.05 |
| ESC 频率 | `auto_tuner_params_t.escFreq` | 0.05 |
| ESC 步长 | `auto_tuner_params_t.escStep` | 0.02 |
| wU | `auto_tuner_params_t.wU` | 0.01 |
| wDu | `auto_tuner_params_t.wDu` | 0.005 |
| 更新幅≤ | `auto_tuner_params_t.maxUpdateFrac` | 0.10 |
| ζmin | `auto_tuner_params_t.zetaMin` | 0.6 |
| ωn max | `auto_tuner_params_t.wnMax` | 0.5 |
| 振荡° | `auto_tuner_params_t.oscMax` | 5 |
| 高速去激活 | `auto_tuner_params_t.highSpeedDeactivateKn` | 15 |
| 窗口 | `auto_tuner_params_t.windowSec` | 125.66（= 2π/escFreq，恰 1 个载波周期） |

> 注：表中为 C 结构体默认值（由各模块 `*_default_params()` 函数返回）；UI 自身的初始值 Kp=1.5、Kd=0.6 与之不同（见 `debug_ui.html` 中 `State.pd`），辨识器初始值已与 C 端对齐。

---

## 6. 内置仿真器

UI 内置一个 **Nomoto 一阶船舶模型** 仿真器，用于无 ECU 时的独立调试：

$$
T\dot r + r = K\delta
$$

- 默认参数：$K=0.18$，$T=8.5$
- 舵角一阶滞后跟随（时间常数 0.5 s）
- 注入小幅噪声模拟传感器抖动
- 仿真周期 = PD 控制周期 `dt`
- 初始舵令 `deltaCmd=0`；每次重新启动同时初始化船模、PD/辨识历史与 ESC 窗口

可修改 `State.sim.K`、`State.sim.T` 调整船舶动态。

---

## 7. 使用场景示例

### 7.1 PD 参数整定

1. 启动仿真器
2. 设置航向目标 90°，观察响应
3. 增大 Kp 加快响应，增大 Kd 抑制超调
4. 调整死区/滤波τ 观察抖动
5. 满意后点击 **"保存"** 固化参数

### 7.2 实时滑块调节

左侧顶部 5 个滑块支持拖动实时调节：

| 滑块 | 作用 | 范围 |
|------|------|------|
| Kp | 比例增益 | 0~5 |
| Kd | 微分增益 | 0~2 |
| 航向目标 | 目标航向 | -180~180° |
| 船速 | 仿真船速 | 0~25 kn |
| 海况 | 仿真海况 | 0~3 |

- Kp/Kd 滑块拖动时同步更新 PD 参数输入框，ECU 连接时自动下发
- 航向目标滑块拖动时实时改变目标航向
- 船速/海况滑块用于仿真器工况切换，观察增益调度自动切换

### 7.3 自动优化验证

1. 切到"优化"标签，设置 ζ/ωn 目标
2. 点击 **"启用"** 开启自动优化
3. 观察右侧 K̂/T̂ 收敛、J 下降、ζ̂/ω̂n 趋近目标
4. 高速（>15 kn）时自动去激活

### 7.4 机动测试

1. 启动仿真器，航向稳定
2. 点击 **"Williamson"** 触发威廉逊掉头
3. 观察"当前段"推进：1/3 → 2/3 → 3/3
4. 完成后自动切回 AUTO_HEADING

### 7.5 增益调度编辑

1. 切到"调度"标签
2. 修改船速/海况/Kp/Kd，或点击 **"+ 新增行"**
3. 点击 **"应用调度表"**
4. 改变船速（修改 `State.sensor.speedKn`），观察自动切换增益

---

## 8. 数据导出

顶栏"数据"组提供三种操作：

| 按钮 | 格式 | 内容 |
|------|------|------|
| **导出 CSV** | CSV | 原始时间序列：index, heading, headingRef, rudder, rudderCmd, error, rate |
| **导出 JSON** | JSON | 含元信息 + 参数快照 + 全部历史数据 |
| **清空** | — | 清空历史缓冲区 |

导出文件名带时间戳，如 `autopilot_2026-07-29T13-20-00.csv`。

**CSV 示例**：

```csv
index,heading,headingRef,rudder,rudderCmd,error,rate
0,0.000,0.000,0.000,0.000,0.000,0.000
1,0.012,0.000,0.000,0.020,-0.012,0.005
...
```

**JSON 结构**：

```json
{
  "meta": { "exportedAt": "...", "sampleCount": 600, "dt": 0.02, "mode": "AUTO_HEADING" },
  "params": { "pd": {...}, "id": {...}, "tuner": {...} },
  "data": { "heading": [...], "headingRef": [...], "rudder": [...],
            "rudderCmd": [...], "error": [...], "rate": [...] }
}
```

导出数据可用于：

- 岸基离线分析（MATLAB/Python）
- 算法参数回归验证
- 故障事后回溯

ECU 的既有 `sensor` 消息未提供目标舵角，监控曲线不补造命令：CSV 的 `rudderCmd` 留空，JSON 对应值为 `null`。JSON 元信息中的 `source` 标明导出时的数据来源。连接与重新启动仿真都会清空旧曲线，避免混合两种来源。

---

## 9. 注意事项

- **独立演示模型**：UI 的 JavaScript 算法用于离线演示，不等同于 C 核心的完整实现及回归结果。实船使用 ECU 端 C 算法，浏览器仅监控与配置。
- **WebSocket 可选**：未连接 ECU 时使用内置仿真器；连接后仿真器自动旁路，UI 仅显示 ECU 上报数据。
- **参数持久化**：UI 的"保存/加载"仅在内存中；真实持久化由 ECU 端 `param_store_t`（`param_store.h`）完成。
- **浏览器兼容**：需支持 Canvas、WebSocket、ES6（Chrome/Firefox/Edge 最新版均可）。

---

## 10. 文件清单

```
control/ui/
├── debug_ui.html       # 调试界面（单文件）
├── README.md           # 本说明文档
└── tests/test_debug_ui.cjs  # Mock DOM/WebSocket 回归
```

运行回归：`node --test control/ui/tests/test_debug_ui.cjs`。测试覆盖默认运行 1000 拍、重新启动、仿真中连接 ECU、断连重连、迟到定时器与旧连接事件、主动参数消息和 ACK。
