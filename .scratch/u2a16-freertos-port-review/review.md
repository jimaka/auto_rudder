# U2A16_FreeRTOS 控制模块移植审查

审查日期：2026-11-05。范围：当前工作区控制任务、板级接口契约、vendor 算法头文件、FreeRTOS RH850 端口、IAR Debug/Release 配置及相关 SPI/CAN 通路。本次仅审查，未修改控制、BSP、内核或工程配置。

## 结论与版本边界

**当前仍有移植缺陷，且板级集成尚未完成。** 9 个算法头文件与原版一致，主要未关闭项位于 RTOS 上下文、任务状态机和底软集成。

收尾复核发现工作区已更新：`autopilot_bridge.c/.h` 已删除，EWP 同步移除引用；任务已补平台初始化、软故障当拍禁止输出及手动重新使能流程。本报告以更新后的当前文件为准，不把旧桥接实现中的缺陷继续列为现状。

当前任务 SHA-256：`8ae47db90d6bc32d1a5c629b54d6d6477776b84aaa868a0a7e35720f9ab456b1`。
当前 EWP SHA-256：`85ea72801d66f2f83c17e883313032378ffd5facad2031c581ea96f9f080dff2`。

下文代码路径均相对 `U2A16_FreeRTOS/`。P1 表示进入对应场景前必须修复，P2 表示接入功能前应修复；严重度不是对实船风险概率的量化。明确区分确定缺陷、条件触发问题、待实现依赖与待板测项。

## 1. 集成阻断：7 个板级接口尚无实现

位置：`Src/User/App/autopilot/ship_platform.h:39–59`；`autopilot_task.c:86`；`Pro/IAR_Pro/U2A16_FreeRTOS.ewp:2463`。

当前工程只有以下接口的声明和调用，没有实现：

- `ship_platform_init`
- `ship_platform_load_config`
- `ship_platform_monotonic_us`
- `ship_platform_read`
- `ship_platform_inhibit`
- `ship_platform_command`
- `ship_platform_fault`

EWP 已移除旧 bridge，但仍纳入控制任务；Debug/Release 的附加链接库与链接选项为空，没有其他对象或库提供这些符号。按当前工程输入，完整构建会因缺少平台定义而无法完成链接。这是静态检查结论，未运行 IAR 链接器。

`BSP_REQUIREMENTS.md` 明确将这些接口列为底软待实现工作，因此删除桥接层本身不是设计错误，也不应为了通过链接重新在控制目录添加假成功桩。应按当前分层约定，在 `autopilot/` 目录外交付实现及验证证据，再加入目标工程。

## 2. P1：RH850 上下文漏保存 R25

位置：`Src/ThirdParty/FreeRTOS-Kernel-11.3.1/portable/Core_RH850G4x/FreeRTOSConfig.h:42`、`portasm.s:76`、`:156`（路径均相对 `U2A16_FreeRTOS/`）。

当前 `configDATA_MODE=0`。该分支保存/恢复 R20–R24、R26–R30，遗漏 R25；初始任务帧也对应省略了 R25。IAR RH850 的 R25 属于可用于保存函数状态的寄存器，不能照搬旧 V850 数据模型对它的处理。ABI 依据：[IAR RH850 Development Guide，页 173–175](https://wwwfiles.iar.com/rh850/EWRH850_DevelopmentGuide.ENU.pdf)。

当任务 A 在 R25 留有活跃变量，抢占它的任务 B 也使用 R25 时，A 恢复后得到 B 的值。影响可能表现为控制参数或局部计算偶发损坏。当前控制产物是否实际使用 R25 仍需 IAR listing 确认，但端口遗漏本身由源码确定。

修复应统一初始栈、保存和恢复布局，不能仅往某一条寄存器列表加项。验收使用两个不同 R25 哨兵的任务，覆盖 tick 抢占、阻塞唤醒和主动 yield；同时核验栈对齐。

## 3. P1（多浮点任务场景）：未保存 FPSR

位置：`Src/ThirdParty/FreeRTOS-Kernel-11.3.1/portable/Core_RH850G4x/portasm.s:56–158` 及初始任务帧。

上下文没有 FPSR 保存/恢复。多个硬件浮点任务或浮点 ISR 可相互覆盖比较条件、舍入及异常状态。RH850 浮点数据使用通用寄存器，问题不是遗漏一套独立 FP 数据寄存器。[Renesas FPU 上下文说明](https://tool-support.renesas.com/autoupdate/support/onlinehelp/csp/V8.11.00/CS%2B.chm/Coding-RI850V4RH.chm/Output/FPU.html)

当前两个演示任务没有浮点计算，不能说此条件已在现状触发。接入姿态融合等浮点任务前，应验证目标 FPU 配置、保存/恢复 FPSR，并进行双任务浮点比较和舍入状态压力测试。

## 4. P2：任务入口参数放错寄存器

位置：`portable/Core_RH850G4x/port.c:117–128`。

`pvParameters` 被放入 R1，R6 却为 0x66666666。IAR RH850 的首个指针参数使用 R6；初始帧恢复后，任务收到的指针会错误。ABI 依据同第 2 项官方手册。

当前 `ap_control_task` 显式忽略 arg，所以暂时没有暴露。首次增加带上下文的任务时会受影响；应按 RH850 ABI 重建初始栈，并用非空参数指针和内容校验验收。

## 5. P1（Release 构建）：目标设备与链接配置未完成

位置：`Pro/IAR_Pro/U2A16_FreeRTOS.ewp:1010–1011`、`:1074–1079`、`:1676–1677`。

Release 仍选择 `UnspecifiedG3M`，主栈/堆字段为 `###Uninitialized###`，链接文件字段为 `lnk0t.icf`；Debug 对应的是目标 R7F702300 及其链接布局。不能把 Release 视为已经验证的 Debug 优化版本。

应同步目标设备、启动与中断配置、内存布局和必要构建选项，分别构建 Debug/Release，检查 map/listing、RAM 占用与控制时序。本环境无 IAR 工具链，未断言具体首条编译/链接错误。

## 6. P2：持续输入或授权故障无法累计到三拍闭锁

位置：`Src/User/App/autopilot/autopilot_task.c:157–166`，关联 `:149–154`。

首次授权丢失、舵机未就绪或 `input_valid()` 失败时，代码立即禁止输出、切到 MANUAL、清 `saw_manual`，随后把故障计数加一。下一拍若仍请求 AUTO，程序在 `if (!saw_manual)` 提前 continue，跳过有效性检查和计数。改回手动时故障计数又被清零。

因此此分支无法实现文件注释约定的“连续三拍软故障闭锁”，也不会产生 `SHIP_FAULT_INPUT` 告警。**输出持续禁止成立，不是仍在输出舵令。** `ship_platform_read()` 直接返回 false 和周期异常的分支仍能正常累计闭锁，不能把问题泛化为所有输入错误。

已使用当前真实任务源码和模拟 RTOS/平台钩子，以严格 C99 编译并注入三拍故障：

| 场景 | 首个故障拍禁止输出 | 三拍后告警数 | 新舵令数（故障开始后） |
| --- | --- | --- | --- |
| 授权 false、read 返回 true | 是 | 0 | 0 |
| 航向 NaN、read 返回 true | 是 | 0 | 0 |
| read 返回 false | 是 | 1 | 0 |

前两项用于覆盖控制侧防御校验；底软按契约返回 false 时走第三项路径。无论采用何种底软实现，控制文件注释与实际状态机应保持一致。

建议分开处理“持续故障诊断/计数”和“等待操作者重新切手动”；重新使能门控不能遮蔽故障检测。若设计明确只要求首拍禁止和手动重置，也应统一修改闭锁策略及文档。

## 7. P2：调度器失败路径尚未接入故障契约

位置：`Src/User/main.c:56–57`。

`vTaskStartScheduler()` 返回后直接进入死循环，没有调用 `ship_platform_inhibit()` 及 `ship_platform_fault(SHIP_FAULT_SCHEDULER)`，与当前 `BSP_REQUIREMENTS.md` 的启动失败要求不一致。应由系统集成方接好该路径，并保证这两个接口不依赖调度器。没有据此断言当前启动失败后实际存在自动舵输出；上电禁止仍是底软必须实现的前提。

## 8. 底软接入前仍需修复的 SPI/CAN 问题

这些缺陷仍存在于底软源码，但当前已没有 bridge 把它们连接到控制任务，不能描述为已启用的控制采集通路。

### SPI 发送固定测试数据

`Src/Sdk/Smart_Configurator/src/smc_gen/Config_MSPI00/Config_MSPI00.c:229–234` 的 `R_Config_MSPI00_Send()` 忽略 `tx_buf`，每次写 `MSPI0.TXDA00.UINT32 = 0x55555555`。BSP 的 SPI_CH1 发送映射仍指向此函数。摘取原函数、模拟寄存器复现：输入 0x12 和 0xE7 都写入 0x55555555。

若后续底软用它发送传感器请求，地址、命令和 CRC 不会按缓冲区发出。需按配置帧宽发送正确数据，再用逻辑分析仪核对请求和响应。

### SPI 同步事务缺少超时、接收完成和片选边界

`Src/Bsp/Bsp_Spi_Api.c:15–26` 忙标志等待无超时，发送后直接读取 RX，未确认接收完成；该函数没有控制 GPIO 片选，当前硬件 CS 配置也全部去激活。底层 Receive 仅直接读寄存器（`Config_MSPI00.c:245–250`）。演示任务 `os_func.c:55` 也访问 SPI_CH1，接入后需明确总线所有权。

底软应提供完整事务、有界超时、错误传播和互斥；控制周期接口应读取已发布快照，不宜直接进入此阻塞采样链。未进行板上波形测试。

### CAN 直发返回值错误

`Src/Bsp/Bsp_Can_Api.c:102–126` 中正常直发分支调用发送后未设置 `ret=true`，仍返回 false。未来若输出接口直接透传该结果，正常本地提交会被判成失败。还须明确“本地提交”和“输出链路确认受理”的区别，不能只修改返回值就宣称符合控制接口契约。

## 9. 已修复、已删除或确认无误的部分

- 当前 `autopilot_task.c:132–167` 已对周期异常、读取失败、授权/输入失效当拍禁止输出、切 MANUAL，并要求重新观察手动请求；旧“软故障前两拍不撤权”的结论已撤回。
- 模式切换会重置 PD，挂起辨识/调参测量状态，重新进入 AUTO 时建立实际舵角基准（vendor `autopilot_core.h:173–188`）；不再报告旧恢复绕过问题。
- `autopilot_task.c:86` 已调用平台初始化；`:205` 已在任务创建失败时禁止输出并报告初始化故障。
- 桥接文件已删除，旧 SCH1 采样年龄下溢、旧 tick 拼接时钟、旧默认参数加载等不再属于当前运行代码；新底软仍须按契约实现和验证。
- 9 个算法头文件与当前 `control/include/` 逐字节一致，前次也已与 PORTING 记录的 `83f5b4ebb93142a97c59284be3477b5e8fb928f3` 提交核对一致。
- 真实 C99 头文件通过 GCC 严格警告编译，自动模式基准、NaN 拒帧及恢复基准的宿主测试通过。
- 核心实例为静态全局；宿主测得约 75,384 字节，不占任务栈。任务静态栈 2048 个 32 位字，约 8 KiB；是否足够需目标板高水位与调用链分析。
- 1 kHz tick 对应 20 ms = 20 tick；任务优先级 3 满足最大优先级数 4 的配置。
- main 中直接 `Os_Task_Init()` 虽注释，启用的 idle hook 在 `os_func.c:279–291` 仍会初始化 BSP 并创建任务，不属于“任务从未创建”。

## 10. 待目标产物验证与建议顺序

另外两项端口疑点尚未取得目标运行证据：`port.c:119` 把 R5 初始化为测试值，若 IAR 产物采用 TP-relative 常量访问需正确初始化 TP；Debug 开启 8 字节对齐，而端口声明 4 字节、当前上下文帧长 124 字节，应核对任务入口及中断调用 C 函数前的 SP。

建议先统一 RTOS 保存/恢复/初始栈的布局，验证 R25、任务参数和 FPSR；同时交付 7 个真实板级接口及目标配置，完成 Debug/Release 构建。随后修复持续故障计数和调度失败路径，验证传感器/执行器事务、故障注入、最坏时序与 HIL。没有必要为了补偿平台问题而修改当前无差异的算法头文件。

本轮验证仅含源码/配置审查、官方 ABI 核对、宿主 C99 编译、真实任务源码加模拟平台运行、SPI 函数摘取及算术复现。未完成 IAR 全工程构建、目标板执行、SPI 波形或实船验证。

临时验证文件：`/tmp/u2a_algorithm_smoke.c`、`/tmp/u2a_io_repro.c`、`/tmp/u2a_port_review/task_fault_current.c` 及对应 mock 头文件。旧 `task_fault_repro.c` 对应更新前任务，其结果不用于描述当前行为。
