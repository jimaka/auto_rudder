# C++ 与 C 分支编程标准及库依赖说明

> 版本：V1.0｜日期：2026-11-17｜用途：底软环境准备、编译配置和算法集成。
>
> 核查范围：`control/` 算法、测试与工具，以及 `U2A16_FreeRTOS/` 参考集成工程。本文列出源码实际引用和部署约定，不表示已通过 MISRA、AUTOSAR 或其他编码规范认证。

## 1. 分支与语言标准

| 项目 | C++ 分支 | C 分支 |
| --- | --- | --- |
| 核查基线 | `main`：`250b26b`；调试扩展分支 `feat/tuner-debug-interface`：`6e97c3a` | `feat/c-port`：`d52aed9`，并包含当前工作区修改 |
| 算法语言标准 | **C++17** | **C99** |
| 宿主机测试语言 | C++17 | C++17，调用 C 算法接口 |
| 算法文件 | `control/include/*.hpp`；main 为 8 个模块，调试扩展分支为 9 个 | `control/include/*.h`，9 个模块 |
| 组织形式 | header-only，命名空间、类、模板和内联函数 | header-only，结构体、`static inline`、定长数组和函数指针 |
| CMake 最低版本 | 3.14 | 3.15 |
| 标准设置 | `CMAKE_CXX_STANDARD=17`、`REQUIRED=ON`、`EXTENSIONS=OFF` | C 设置为 99；测试所需 C++ 设置为 17；均为 `REQUIRED=ON`、`EXTENSIONS=OFF` |
| 目标运行库 | C++ 标准库、数学运行库和对象初始化支持 | C 标准运行库及数学运行库；纯 C 算法不要求目标提供 C++ 运行库 |

C 分支是从 `feat/tuner-debug-interface` 移植的，不是与任意版本 `main` 自动等价。数值对拍应选取[移植记录](../control/C语言移植修改记录.md)指定的同源版本。

两条分支的 `ar_headers` 都是 **CMake INTERFACE 目标**，用于传递头文件路径和编译选项，不生成需要单独链接的算法 `.a/.lib`。header-only 仍会产生代码并依赖相应运行库，也不保证所有函数都被编译器实际内联。

## 2. 编程约定

### 2.1 两条分支共同遵守

- 算法层只处理输入、状态、配置和结果，不直接访问寄存器、驱动或 RTOS；任务与板级实现负责调用和同步。
- 控制量采用 `double`。目标要求 `sizeof(double)==8`、`DBL_MANT_DIG==53`、`DBL_MAX_EXP==1024`；协议整数用明确位宽类型，长度与容量用 `size_t`。
- 在接口处明确单位、方向、有效范围和失败返回；检查 NaN/无穷大、非法周期、数组容量和空指针，不通过强制转换掩盖错误。
- 禁止改变有限性检查等语义的快速数学优化；跨平台数值验证使用规定容差，不能默认不同编译器逐位一致。
- 头文件直接包含自身需要的标准头，避免依赖其他头的间接包含；既有代码中的间接包含应在交叉编译时检查。
- 控制对象使用静态或受控长生命周期；周期路径不分配/释放堆内存，不进行阻塞 I/O、无界等待或同步日志。
- 本文是项目集成约定。若要求 MISRA C/C++ 等合规，需另行指定版本、静态分析工具及偏差处理流程。

### 2.2 C++ 分支

- 使用 `namespace ar`，类封装状态，构造函数完成初始化；只读操作使用 `const`，编译期常量使用 `constexpr`，模板保留有界容量设计。
- 当前代码含 `std::vector` 和 `std::function`。前者需要动态存储，后者是否分配取决于实现和所存 callable，不能把整个算法库描述为“无堆”。
- 部署前统计初始化、机动序列和参数存储中的分配点。若要求全静态，须改造相关实现或选用 C 分支；仅关闭异常不能消除内存分配。
- 核心对象不得放任务栈；关闭异常/RTTI 前需验证标准库与失败路径，并在任务外层补齐输出检查。

### 2.3 C 分支

- 头文件使用 include guard，函数定义使用 `static inline`；以 `#ifdef __cplusplus` 包围 `extern "C"`，供 C++ 测试调用。
- 类型采用 `xxx_t`，函数采用 `<模块>_<动作>`；对象指针为首参，只读对象使用 `const xxx_t *`。
- 构造函数改为显式 `*_init()`，默认参数由 `*_default_params()` 返回；必须先初始化再调用，默认值不能代替本船签发配置。
- 容器改为定长数组＋有效数量，模板环形缓冲改为固定类型；回调采用函数指针＋`void *user`，明确上下文生命周期。
- 调用者须校验容量并处理失败，不把历史移植说明中的“超出截断”作为统一接口约定。例如当前 `gain_schedule_set_table()` 对非法或超容量表返回失败。
- 算法 9 个头文件中未使用 `malloc/calloc/realloc/free`。此结论不覆盖仿真器：`control/sim/` 仍有 `malloc/realloc/free`。

## 3. 算法实际引用的标准库

以下是 `control/include/` 的标准头文件直接引用清单。标准头由工具链提供，不是需要逐个下载安装的第三方包。

### 3.1 C++ 分支

| 标准头 | 使用内容与用途 | 主要模块 |
| --- | --- | --- |
| `<cmath>` | `std::abs/round/sqrt/sin/cos/isfinite` 等，角度、PD、辨识和自动调参计算 | `angle_utils`、`pd_controller`、`nomoto_identifier`、`auto_tuner`、`param_store` 等 |
| `<algorithm>` | `std::min/max` 等数值边界处理 | `gain_schedule`、`auto_tuner`、`autopilot_core` |
| `<vector>` | 增益表、机动航段及参数序列化缓冲等动态容器 | `gain_schedule`、`maneuver_sequencer`、`param_store`；`autopilot_core` 也使用 vector |
| `<functional>` | `std::function` 存储 I/O、时钟等回调 | `param_store`；`maneuver_sequencer` 也直接包含该头 |
| `<cstdint>` | 固定位宽整数、计数与存储格式 | `auto_tuner`、`param_store` |
| `<cstring>` | `std::memcpy`，参数编解码 | `param_store` |
| `<array>` | `nomoto_identifier.hpp` 直接包含；核查版本未见 `std::array` 实际实例 | `nomoto_identifier` |

说明：`pd_controller.hpp` 等存在通过项目头间接取得标准库声明的情况；表中用途按实际调用归类。`std::deque` 只出现在历史修改注释中，现有自动调参环形缓冲已采用固定数组，不列为实际容器依赖。

### 3.2 C 分支

| 标准头 | 实际依赖 | 用途 |
| --- | --- | --- |
| `<math.h>` | `fabs/round/ceil/floor/fmin/fmax/sqrt/sin/cos/isfinite/NAN` | 控制计算、舵角量化、边界及有限性检查 |
| `<stdbool.h>` | `bool/true/false` | 状态及接口返回值 |
| `<stdint.h>` | 固定位宽整数类型 | 计数、CRC 和参数格式 |
| `<stddef.h>` | `size_t/NULL` | 长度、索引和指针检查 |
| `<string.h>` | `memcpy/memset` | 固定数组、状态初始化和参数序列化 |
| `<float.h>` | `DBL_EPSILON` 等 | 浮点量化及边界误差处理 |

`isfinite`、`NAN` 等可由宏实现，不应把全部条目都当作需要独立链接的函数符号。算法头本身没有 `stdio.h`、`stdlib.h`、文件系统或终端接口依赖。

### 3.3 项目自有模块

两条分支都包含以下自研模块；它们是项目源码，不是外部库：

| 模块 | 职责 |
| --- | --- |
| `angle_utils` | 角度归一化与角差 |
| `pd_controller` | PD、滤波、限幅、舵速限制及量化 |
| `gain_schedule` | 按船速与海况查询增益 |
| `nomoto_identifier` | Nomoto 模型在线辨识 |
| `auto_tuner` | 极点配置、ESC、稳定门及回退 |
| `maneuver_sequencer` | 机动航段与切换 |
| `param_store` | 参数序列化、CRC 和存储回调 |
| `autopilot_core` | 模式与每拍控制编排 |
| `tuner_debug_api` | 调试接口；C 分支和 C++ 调试扩展分支提供，所查 main 没有该文件 |

在上述算法核心的直接引用中，未发现 Eigen、Boost、CMSIS-DSP、PyTorch、TensorFlow 等第三方算法库。MMG 仿真及 FNN 研究资料不属于这里列出的自动舵核心依赖。

## 4. 板端、测试和工具分别需要哪些库

| 依赖 | 使用位置 | 是否需要进入 MCU 固件 |
| --- | --- | --- |
| C / C++ 标准运行库、数学库 | 算法及启动环境 | 按所选分支需要；版本随交叉工具链记录 |
| FreeRTOS 11.3.1、RH850G4x port | `U2A16_FreeRTOS` 任务及调度 | 参考集成工程需要，纯算法头不直接依赖 |
| Renesas 设备头、Smart Configurator、Sta_Lib、BSP | 启动、寄存器与外设驱动 | 参考板级工程需要 |
| GoogleTest **v1.14.0**，`GTest::gtest_main` | 两条分支的 `control/tests/` | 不需要；CMake 通过 FetchContent 获取，仅供宿主机测试 |
| CMake / CTest | 配置、构建和运行宿主机测试 | 不进入固件；CMake 不是算法运行库 |
| Python 3、NumPy **>=1.20**、Matplotlib **>=3.5** | 当前 `control/tools/requirements.txt` 及绘图/验证脚本 | 不需要，仅宿主机；这些是最低版本，尚非精确锁定版本 |
| `shipmmg` | C 分支 `cross_check_mmg.py` 的外部 MMG 对照验证 | 不需要；可选，未在上述 requirements 中固定版本，使用时单独记录 |
| FFmpeg / Pillow | `animate_sim.py` 的视频/GIF 导出 | 不需要；按导出格式准备，非核心算法依赖 |
| POSIX `<unistd.h>` / Windows `<io.h>` | 调试 CLI 的终端检测 | 不需要；不能直接当作 MCU 标准接口使用 |

宿主机 C++ 仿真还引用 `<string>/<chrono>/<cstdio>/<cstring>` 等；C++ 调试扩展 CLI 使用 `<iostream>/<sstream>`。C 仿真/CLI 另外使用 `<stdio.h>/<stdlib.h>/<time.h>/<errno.h>/<limits.h>/<ctype.h>/<inttypes.h>` 等标准头。它们支持文件、内存、解析和终端操作，不应据此给纯算法固件增加文件系统或命令行运行环境。

**底软最小准备范围**：C 部署为 C99＋C 数学运行库＋FreeRTOS/移植层＋板级 SDK/BSP；C++ 部署还需经验证的 C++17 标准库、对象构造和内存管理支持。宿主机测试虽然使用 C++，并不要求 C 分支固件链接 C++ 标准库。

## 5. 编译、链接与集成注意事项

1. **宿主机与 MCU 分开配置**：仓库 CMake 主要构建测试、仿真和 CLI。C 分支顶层 `project(... C CXX)` 即使关闭测试仍声明两种语言；仅 C 的嵌入式工具链宜直接集成算法头和目标任务，或单独提供交叉构建工程。
2. **数学库按工具链处理**：当前 CMake 用 `check_library_exists(m sqrt ...)` 探测，并在适用的 C 可执行目标上链接 `m`。GCC 类工具链可能需要 `-lm`；IAR 使用对应 DLIB/数学运行库配置，不直接套用 `-lm`。参考 Debug 工程引用 `DLib_Config_Normal.h`，Debug/Release 须分别核对。
3. **不要依赖隐含链接**：C++ 目标通常由 C++ 编译驱动处理标准库依赖，仍须确认目标 ABI 与数学符号解析；“C++ 一定自动链接 libm”不是跨工具链保证。
4. **区分要求与现状**：CMake 当前只在部分 Debug 目标启用 `-Wall -Wextra -Wpedantic`，测试/部分工具另有设置；并未统一设置 `-Werror`。交付时应检查 Debug/Release 警告，清零或记录批准豁免。
5. **静态检查双精度**：C++ 可用 `static_assert`；C99 不应直接引入 C11 `_Static_assert`。两者均可先用 `<float.h>` 的预处理条件检查尾数/指数，C99 的尺寸检查可用编译期数组长度断言。
6. **固定头文件来源**：C 板端使用 `autopilot/inc/` vendor 副本，按 [PORTING.md](../U2A16_FreeRTOS/Src/User/App/autopilot/inc/PORTING.md) 从 `control/include/` 整体同步。当前 vendor 记录来源为 `83f5b4e`，不能仅凭分支 HEAD 判断实际部署版本。
7. **依赖交付**：记录编译器/运行库、FreeRTOS、SDK、算法提交及配置版本。离线宿主机测试需预置 GoogleTest v1.14.0 源码，不能假设首次构建可访问网络。

## 6. 核查依据与交付检查

本次依据分支源码和工作区配置静态核查，未执行目标编译或库兼容性认证。主要依据：

- C++：`git show main:control/CMakeLists.txt`、`git show main:control/include/<模块>.hpp`；调试扩展同路径使用 `feat/tuner-debug-interface`。
- C：[control/CMakeLists.txt](../control/CMakeLists.txt)、[算法头目录](../control/include)、[移植记录](../control/C语言移植修改记录.md)。
- 宿主机：[测试配置](../control/tests/CMakeLists.txt)、[仿真配置](../control/sim/CMakeLists.txt)、[工具配置](../control/tools/CMakeLists.txt)、[Python 依赖](../control/tools/requirements.txt)。
- 板端：[IAR 工程](../U2A16_FreeRTOS/Pro/IAR_Pro/U2A16_FreeRTOS.ewp)、[任务封装](../U2A16_FreeRTOS/Src/User/App/autopilot/autopilot_task.c)、[部署环境需求](嵌入式部署环境需求.md)。

底软交接时确认：所选分支及实际算法副本、语言标准、64 位 double、数学符号链接、内存策略、运行库与目标 ABI、目标编译结果及版本清单。后续新增库须注明用途、版本、许可证、内存/实时开销及是否进入 MCU 固件。
