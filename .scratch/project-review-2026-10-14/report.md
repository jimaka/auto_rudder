# 全项目审查：现存缺陷与设计风险

审查日期：2026-10-14。基线提交：`15c8f94f98de5e01d943dcf2feb997b67a93bae7`。

本次检查了控制核心、PD、增益调度、辨识、自动优化、机动、参数存储、仿真与验收工具、Web 调试界面、构建和主要架构文档；对下述重点问题做了可运行复现。未修改产品代码。未进行目标 ECU、HIL 或实船验证；没有把历史报告中的问题直接视为现存缺陷，也没有逐篇核验研究文档的外部文献。

结论：模块分层值得保留，但当前更适合作为算法开发与验证工程。最需要处理的是默认启动路径的模型可信度、配置生效与安全回退的契约，以及测试实际覆盖的运行方式；无需为此推倒现有架构。

## 1. 本次验证结果

| 验证 | 结果 |
|---|---|
| `cmake --build control/build -j 4` | 成功，使用现有构建目录及缓存依赖 |
| `ctest --test-dir control/build --output-on-failure -j 4` | **204/206 通过**；`sim_all`、`sim_validate` 失败 |
| Python 工具测试 | 60/60 通过 |
| 调参 CLI 验收 | 49 PASS / 0 FAIL |
| 文档格式工具单元测试 | 14/14 通过；这不等于全部文档内容或渲染通过 |
| 本报告 C99 复现程序 | 复现配置、机动、加载边界和默认冷启动行为 |
| 复现程序 UBSan 检查 | Zigzag 大循环数触发有符号整数溢出 |
| Node UI 测试 | 未运行：当前环境找不到 `node` / `nodejs`；UI 结论来自源码检查 |

Python 工具测试包含部分 CTest 已调用的验证，不应把这些数量直接相加计算覆盖率。

## 2. 优先处理的问题

### 2.1 P1：物理范围合法被当成模型可信，默认启动会过早建立基线

证据：[`nomoto_identifier_valid()`](../../control/include/nomoto_identifier.h#L231) 只检查 K/T 有限且落在物理范围内；[`auto_tuner_tick()`](../../control/include/auto_tuner.h#L746) 在 excited + valid 后即可建立基线。当前接口没有样本充分性、估计置信度或独立模型质量状态。

使用默认 `autopilot_core_init()`、默认调度表、50 Hz、无扰动、船速 8 kn、30° 航向目标，并连接仓库自身 Nomoto 仿真对象，得到：

```text
真实模型 K/T = 0.2 / 8
首次建基线时间 = 14 s
用于建基线的估计 K/T = 0.0792198 / 1.15295
120 s 内航向峰值 = 41.4822°（相对 30° 目标约 38.27% 超调）
```

同样测试慢船 K/T=0.1/20 时，第 32 秒用约 0.039287/1.10215 建基线。上述测试没有预先注入真实模型增益；它说明“通过物理范围和估计模型稳定门”不能证明估计已经足够可信。没有据此声称真实船舶一定失稳。

建议：区分 `physically_valid` 与允许接管控制的模型质量；增加独立的接管条件、增益变化约束及默认冷启动回归。保留经标定的调度表直到辨识具备足够证据。避免仅通过降低物理范围门槛或放宽超调标准解决问题。

### 2.2 P1：当前闭环性能仍未达到项目自己的验收门槛

证据：[`simulator_compute_metrics()`](../../control/sim/simulator.h#L298) 规定调节时间 ≤30 s、操舵频次 ≤6/min。本次实测：

| 场景 | 实测 | 门槛 |
|---|---:|---:|
| `step_slow` / `slow_nodist` | 调节时间 35.72 s | ≤30 s |
| `typical_dist` | 操舵频次 12/min | ≤6/min |

这是现存的已知失败，不是本次新引入。单元测试全过不能替代闭环性能验收。这里的“操舵频次”沿用当前代码的计数口径，不直接等同于实船舵机磨损频次。

建议：把这两项保留为明确的质量阻塞项，分别分析慢船响应和扰动下的操舵行为；若需求门槛需要调整，应给出工程依据及新旧指标对照。

### 2.3 P1/P2：机动参数校验仍不完整，既有不可达航段，也有整数溢出

证据：[`maneuver_sequencer_u_turn()`](../../control/include/maneuver_sequencer.h#L224) 与 [`maneuver_sequencer_williamson()`](../../control/include/maneuver_sequencer.h#L212) 拒绝零舵角，却接受负 `d_max`。

复现 `u_turn(psi0=0, right=true, d_max=-25)`：生成的首段指令是 -25°，航向触发阈值却是 +180°。按指令方向转过 400° 后仍在第 0 段。Williamson 也会生成 -25° / +60° 的矛盾组合。这些输入应被拒绝，或者按明确规则镜像方向。

另一个已确认边界问题：[`zigzag()`](../../control/include/maneuver_sequencer.h#L242) 在校验前计算 `2 * n`。`n=INT_MAX` 会被 UBSan 报告有符号溢出；容量只有 32 的情况下，函数还会按传入 n 循环，而不是按可容纳航段数结束。大循环数与容量必须先校验，不能靠最终截断保证安全。

建议：所有预置机动共用参数校验；方向只由一个明确来源决定；循环数在乘法前检查。自定义 `set_legs()` 也应有可返回失败的校验入口，验证模式、阈值、next 和容量。不可达的转向段需要明确的超时/中止契约。

### 2.4 P1：调参配置先覆盖再发现错误，会丢失可用基线

证据：[`auto_tuner_set_params()`](../../control/include/auto_tuner.h#L340) 直接覆盖整组参数并 reset，没有返回值。参数合法性主要在下一次 `tick()` 才检查。与已有 PD、辨识器、调度表的校验后提交方式不一致。

复现：已有基线后设置 `escStep=-1`，参数被保留、基线被清空；下一拍返回 invalid。此后有效传感器输入也不能恢复，必须再次修正配置。CLI 的 [`setparam`](../../control/tools/tuner_debug_cli.c#L241) 对这种有限但非法的值仍会回复 `OK`。

建议：提供 `try_set_params()`，先检查单字段与跨字段约束，再一次性提交；失败保留旧配置、基线和运行状态，并让 CLI/UI 显示拒绝原因。运行时校验继续保留为最后一道防线。

### 2.5 P1 设计风险：高速去激活后，冻结旧增益的同时也绕过模型稳定门

证据：[`auto_tuner_tick()`](../../control/include/auto_tuner.h#L729) 超速后停止调参；只有尚未建立基线时才读取调度增益。另一方面 [`prepare_output_()`](../../control/include/auto_tuner.h#L656) 的 `known` 和最终稳定门都依赖 `enabled_`。

复现：先用 K/T=0.1/20 建立 Kp/Kd=8/58 的基线；随后输入船速 20 kn、新有效模型 K/T=0.5/3、调度值 1/0.4。返回仍为 8/58，`valid=true`，但同一组增益对新模型调用当前稳定门返回 false。

冻结优化可能是有意策略；问题在于同时失去调度接管与安全检查。复现确认的是“不满足自身稳定包络却仍标有效”，不能直接推断物理系统已经不稳定。

建议：分离优化使能、增益所有权和安全校验。明确高速时使用经标定调度表还是保留旧中心，并规定切换过程与适用模型；禁止仅因 ESC 停止而自动取消其他安全约束。

### 2.6 P1/P2：ECU 监控界面仍把本地状态显示成操作结果

证据来自 [`debug_ui.html`](../../control/ui/debug_ui.html#L1519)：

- “ESC 一步”“回退基线”“启动/停止机动”“加载参数”等回调只修改浏览器状态；没有对应 ECU 请求，但按钮在 ECU_MONITOR 下仍可用，并显示完成类日志。
- [`params_ack`](../../control/ui/debug_ui.html#L1622) 被拒绝时只记日志，之前已经更新的本地参数和模式没有恢复，也没有独立的“待应用/已生效”状态。
- [`updateStatusUI()`](../../control/ui/debug_ui.html#L1210) 的模式、K/T、J 等来自本地 State；接收协议只更新传感器数据，不能据此确认这些数值是 ECU 当前值。
- [`psSaveBtn`](../../control/ui/debug_ui.html#L1559) 使用临时 State 和简单加和生成所谓 CRC，`ps_crc` 始终显示 OK；没有对应 C 的 CRC32 校验。离线刷新页面也没有持久化恢复路径。

已修复的“ECU 连接时离线仿真还在运行”问题没有重报。本次问题是剩余操作和状态的来源边界。

建议：明确区分编辑值、已请求值、ECU 确认值；在线模式禁用未实现的命令，并显示状态来源。操作日志应等待可匹配的 ACK；存储状态由真实读写与校验结果驱动。

## 3. 架构与工程化问题

### 3.1 P2：C 与 JavaScript 双份控制逻辑已经出现语义差异

证据：JS [`tunerTick()`](../../control/ui/debug_ui.html#L883) 有持久的 `userEnabled`；C [`auto_tuner_tick()`](../../control/include/auto_tuner.h#L729) 每拍只按船速重算 enabled。C 的 suspend 是生命周期钩子，下一次 tick 会重新使能，不能作为用户禁用开关。

此外，JS 配置表单允许 `oscMax=0`，也不限制 `wn<=wnMax`，下一拍 tunerTick 却拒绝这些配置。PD、辨识、机动、调参的大量逻辑在两种语言间重复维护；仿真器多处也重复极点配置公式，与“公式唯一来源”的说明不一致。

建议：先统一配置、状态、使能和错误码契约，再使用同输入同输出的 C/JS 差分测试。长期可让 UI 调用共享算法实现或只负责设备遥测与操作；不需要仅为减少文件行数立即重写全部界面。

### 3.2 P2：验证重点与实际默认运行方式不完全重合

证据：[`simulator_run_step()`](../../control/sim/simulator.h#L322) 预先按真实 K/T 安装增益，并禁用自动优化；[`simulator_run_validation()`](../../control/sim/simulator.h#L1257) 也采用此方式。这对隔离 PD 性能合理，却不能替代“默认调度 → 辨识 → 建基线 → ESC”的端到端验证，见 2.1。

[`simulator_run_esc()`](../../control/sim/simulator.h#L682) 的 PASS 要求至少结算一个窗口、模型精度和增益有界，没有要求性能优于关闭 ESC 的同工况对照。因此 `sim_esc` 通过目前只能支持其实现的这些判据，不能证明 ESC 有优化收益。

CTest 只集成部分 Python 测试，没有统一运行 UI 测试、其余工具测试、49 项 CLI 验收及文档工具测试。仓库未见受版本控制的 CI 配置。另 [`run_bugfix_validation.py`](../../control/tools/run_bugfix_validation.py#L99) 遇到场景 FAIL 仍可返回 0；它适合采集报告，但直接作为质量门会漏报失败。

建议：增加默认启动与模型改变场景；在相同模型、扰动和参考下比较固定调度、仅辨识建基线、开启 ESC 三组结果。建立统一检查入口，并区分“报告成功生成”和“性能验收通过”的退出码。

### 3.3 P2：诊断缓冲常驻生产状态，内存与清零成本偏高

证据：[`auto_tuner_t`](../../control/include/auto_tuner.h#L183) 内嵌三个 3000 点 double 数组。主机实测：

```text
sizeof(auto_tuner_t) = 72480 bytes
sizeof(autopilot_core_t) = 75384 bytes
三个诊断缓冲合计 = 72048 bytes（含索引字段）
```

当前真实窗口统计已使用独立累计量，数组仅供诊断；仓库中的缓冲内容读取主要是测试，调试快照只取其样本数。每次 [`clear_window_()`](../../control/include/auto_tuner.h#L454) 仍清零所有数组。振荡回退等路径可能反复执行该清零。

固定数组和无堆分配本身是合理选择，但不等于 MCU 内存和最坏执行时间已经合格。上述 sizeof 是主机 ABI 数值，目标 ABI、RAM 和任务栈预算需实测。

建议：把诊断历史设为可选外置缓冲或编译开关；清窗口优先复位索引，只有需要读取全部未写槽位时才初始化内容。避免直接把如此大的 core 放入小型 RTOS 任务栈。

### 3.4 P2 接口风险：参数加载与运行时配置没有完整的校验和应用闭环

复现：构造 K=-1、正确 CRC 的合法格式数据，`param_store_load()` 返回 true，而 `control_params_validate_range()` 返回 false。

这里必须保留契约区别：[`软件设计与架构文档`](../../软件设计与架构文档.md#L718) 已明确规定范围校验属于调用方，因此不能单凭这一结果认定 load 违反架构契约；但 [`param_store.h` 文件头](../../control/include/param_store.h#L7) 仍宣称 load 后会做物理检查。仓库也没有“读取—校验—整体应用到 core”的生产集成入口，不能假定外围已补齐。

建议：提供更难误用的 `load_validated` / 配置应用事务，失败保持旧配置。同步说明哪些配置会持久化、哪些只是诊断或运行状态。BSP、掉电事务、传感器新鲜度与看门狗属于外部集成工作；对于纯算法库这不是缺文件的错误，但在宣称完整 ECU 产品时必须补齐。

### 3.5 P2：设计现状、历史缺陷与未来方案混在文档中

例如 [`ESC减参方案设计文档`](../../docs/ESC减参方案设计文档.md#L361) 把双时基、3000 点截断代价、最终载波未检查、suspend 未清测量状态列为“当前代码”问题。当前源码已经修复其中多项：真实 dt 累积、独立全窗统计、最终输出门及生命周期清理均已存在。

旧优化报告的 117 项测试快照也不能替代本次 206 项结果。文档数量多而状态不清晰，会导致反复修复旧问题、错误评估新方案收益。

建议：给现状说明、历史审查、待实施提案分别标注基线提交和状态；测试结果由统一入口生成简短快照。避免仅靠人工批量改默认值维持一致性。

## 4. 建议处理顺序

1. 修复机动输入校验、配置先验校验及在线 UI 的操作结果语义；这些问题边界清楚，适合独立整改。
2. 明确模型接管条件和高速增益策略，补默认冷启动、工况变化及失败恢复的闭环回归。
3. 解决当前两项性能失败；增加 ESC 开关对照，再判断算法复杂度是否带来实际收益。
4. 统一 C/UI 配置契约、测试入口与文档版本；按实际 ECU 预算裁减诊断状态。

当前应保留的设计包括：算法与 IO 分离、core/tuner/identifier 的职责划分、显式的控制输出状态、PD 限幅与量化检查、可复现仿真和独立工具测试。主要问题出在模块之间的接管条件与契约，而非需要重新设计全部模块。

## 5. 复现方法与附件

在仓库根目录执行：

```bash
cc -std=c99 -Wall -Wextra -Wpedantic \
  -fsanitize=undefined -fno-sanitize-recover=undefined \
  -I control/include -I control/sim \
  .scratch/project-review-2026-10-14/probe.c -lm \
  -o /tmp/auto_rudder_review_probe
/tmp/auto_rudder_review_probe
/tmp/auto_rudder_review_probe overflow
```

最后一条命令用于复现 UB，预期非零退出。程序是审查探针，不是已经加入工程门禁的回归测试。

其他检查命令：

```bash
cmake --build control/build -j 4
ctest --test-dir control/build --output-on-failure -j 4
python3 -m unittest discover -s control/tools/tests -v
python3 control/tools/tuner_debug_accept.py --exe control/build/tools/ar_tuner_debug
python3 scripts/test_doc_format.py
# 有 Node 环境时：
node --test control/ui/tests/test_debug_ui.cjs
```

附件：[复现源码](probe.c)、[复现输出](probe.log)、[UBSan 输出](ubsan.log)、[CTest 日志](ctest.log)、[工具测试日志](tools.log)、[CLI 验收](accept.log)、[文档工具测试](doc-tests.log)。
