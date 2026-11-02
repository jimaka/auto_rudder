/* autopilot_bridge.h
 * 自动舵 BSP 桥接层（U2A16_FreeRTOS / RH850 R7F702300）
 *   实现 ship_platform.h 板级契约（8 个钩子），并提供参数固化抽象。
 *   当前多数硬件来源未就绪，桩一律“失效导向安全”：读数无效 → 安全网保持 MANUAL。
 */
#ifndef AUTOPILOT_BRIDGE_H
#define AUTOPILOT_BRIDGE_H

#include <stdbool.h>
#include "ship_platform.h"
#include "param_store.h"

/* SCH1 六轴 IMU（SPI CH1）转向率通路开关。
 * 默认 0：SCH1.c 高层初始化序列（SCH1_init 等）整体被注释、传感器不会进入测量态；
 *        且 SPI CH1 与演示任务并发访问无互斥、Bsp_Spi_SendAndRead 的 CS 帧界未验证。
 * 置 1 前须完成：1) 补齐 SCH1 初始化序列；2) SPI CH1 访问互斥；3) 示波器验证帧界时序。 */
#ifndef AP_BRIDGE_ENABLE_SCH1_RATE
#define AP_BRIDGE_ENABLE_SCH1_RATE 0
#endif

/* 注入 Flash 读/写/时钟回调（当前读写为失败桩，见 autopilot_bridge.c TODO）。 */
void ap_bridge_param_store_init(param_store_t *store);

/* 故障闭锁状态（供调试/诊断任务查询；故障经 ship_platform_fault 上报后在此可读）。 */
bool ap_bridge_fault_latched(void);
ship_fault_t ap_bridge_last_fault(void);

/* 模式开关/目标航向输入（当前无人调用，保持 MANUAL；TODO 接模式开关后由此注入）。 */
void ap_bridge_set_auto_request(bool enable, double target_heading_deg);
void ap_bridge_set_sea_state(int sea_state);

#endif /* AUTOPILOT_BRIDGE_H */
