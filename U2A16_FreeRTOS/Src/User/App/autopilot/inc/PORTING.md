# PORTING — 自动舵控制算法库 vendor 记录

本目录（`inc/`）下 9 个头文件为自动舵控制算法库的原样拷贝（vendor），**内容未做任何修改**。

## 来源

- 来源仓库：auto_rudder（本仓库）
- 来源路径：`control/include/`
- 来源 git 提交：`83f5b4ebb93142a97c59284be3477b5e8fb928f3`
- 同步日期：2026-11-02

## 文件清单

| 文件 | 说明 |
| --- | --- |
| angle_utils.h | 角度环绕/归一化工具 |
| pd_controller.h | PD 控制器（限幅/死区/微分滤波/量化） |
| gain_schedule.h | 增益调度表（船速 × 海况） |
| nomoto_identifier.h | Nomoto 一阶模型 RLS 在线辨识 |
| auto_tuner.h | 自动调参编排（ESC 微调/稳定门/回退） |
| maneuver_sequencer.h | 机动序列（Z 形试验等） |
| param_store.h | 参数序列化/CRC/持久化抽象（回调注入） |
| autopilot_core.h | 核心集成：模式状态机 + 每拍闭环入口 |
| tuner_debug_api.h | 调参调试只读接口 |

## 同步规则

- 算法修复/演进在 `control/include/` 进行，验证通过（`ctest --test-dir control/build`）后整目录覆盖拷贝到本目录，并更新本文件的提交哈希与日期。
- 禁止在本目录内直接修改上述 9 个算法头文件。
- 禁止在 `autopilot/` 控制目录内添加寄存器访问、驱动代码、板级适配或第二层 BSP 转发接口；控制算法与板级实现必须保持分离。

## 移植要点（IAR EW RH850 / U2A16）

- 全部为 C99 header-only（`static inline` + `extern "C"`），无 malloc/printf/FILE 依赖。
- 全部使用 double（64 位）浮点：编译配置必须 `--64bit_doubles`（ewp `GenDoubleSize=1`）并使能 FPU（ewp `GFloatingPointUnit2=3`），Debug/Release 均已配置。
- `autopilot_core_t` 实例 75,384 字节（x86-64/gcc 实测；主要为 auto_tuner 环形缓冲），必须放 RAM 静态区，禁止放任务栈——见 `autopilot_task.c`。

## 板级接口

- `../ship_platform.h` 由控制模块拥有和维护，是控制模块与底软之间的唯一板级接缝。
- 底软负责人在 `autopilot/` 目录外实现该头文件声明的全部函数，不得把实现或适配层放回控制目录。
- 接口语义、实时要求和验收测试见 `../BSP_REQUIREMENTS.md`。
