/* autopilot_task.h
 * 自动舵控制任务胶水（U2A16_FreeRTOS / FreeRTOS 11.3.1 静态分配）
 *   在 Os_Task_Init()（os_func.c）中调用 autopilot_task_init() 注册。
 */
#ifndef AUTOPILOT_TASK_H
#define AUTOPILOT_TASK_H

#include <stdbool.h>

/* 初始化自动舵控制任务（幂等）。
 * 创建静态任务（优先级 3、栈 2048 words）；
 * 底软初始化、算法初始化与参数装载在任务首帧内完成，任一失败则直接故障闭锁。
 * 返回 false：任务创建失败（调用方保持禁止输出，不得重试热启动）。 */
bool autopilot_task_init(void);

#endif /* AUTOPILOT_TASK_H */
