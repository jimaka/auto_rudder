/***********************************************************************************************
    \file    Bsp_Sys_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_SYS_API_H_
#define _BSP_SYS_API_H_

#include "Bsp_Sys.h"

// 定义复位原因
typedef enum {
	SYS_RST_POR = 0,		// 掉电上电复位
	SYS_RST_POWEROFF,		// 掉电关机复位
	SYS_RST_EXT,			// 外部复位
	SYS_RST_PVMON,			// 主电源电压监控复位
	SYS_RST_SWSRESA,		// 软件触发系统复位
	SYS_RST_ECM_SYS = 6,	// ECM错误控制模块系统复位
	SYS_RST_WDTBA,			// 看门狗复位
	SYS_RST_SWARESA,		// 软件触发应用复位
	SYS_RST_ECM_APP,		// ECM错误控制模块应用复位
	SYS_RST_HWBISTF0 = 12,	// 硬件内置自检0复位
	SYS_RST_HWBISTF1,		// 硬件内置自检1复位
	SYS_RST_HWBISTF2,		// 硬件内置自检2复位
	SYS_RST_DEEPSTOP,		// 深度休眠唤醒复位
	SYS_RST_ICUMHB_SYS,		// HSM软件系统复位
	SYS_RST_ICUMHB_APP,		// HSM软件应用复位
} enBspRstType;

#define Bsp_Sys_Nop()	__NOP()

void Bsp_Sys_IrqGlobleEnable(void);
void Bsp_Sys_IrqGlobleDisable(void);
void Bsp_Sys_IrqVectorMapping(uint32_t vector);
void Bsp_Sys_IrqInit(void);
void Bsp_Sys_WriteProtect(volatile uint32 *KCPROT, volatile uint32 *reg, uint32 val);
void Bsp_Sys_SoftwareReset(void);
enBspRstType Bsp_Sys_GetResetSource(void);
void Bsp_Sys_JumpToApplication(uint32_t app_addr);
void Bsp_Sys_NopInstruct(void);

#endif /* END */
