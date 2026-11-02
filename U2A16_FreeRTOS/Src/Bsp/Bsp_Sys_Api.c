/***********************************************************************************************
    \file    Bsp_Sys_Api.c
    \brief

    \version
***********************************************************************************************/
#include "r_cg_macrodriver.h"
#include "Bsp_Sys_Api.h"

/**********************************************************************************
Function	: Bsp_Sys_IrqGlobleEnable
Description : 使能全局中断
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_IrqGlobleEnable(void)
{
	__enable_interrupt();
}

/**********************************************************************************
Function	: Bsp_Sys_IrqGlobleDisable
Description : 关闭全局中断
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_IrqGlobleDisable(void)
{
	__disable_interrupt();
}

/**********************************************************************************
Function	: Bsp_Sys_IrqVectorMapping
Description : 中断向量地址映射
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_IrqVectorMapping(uint32_t vector)
{
	__LDSR(Reg_CPU_EBASE, 1, vector);
}

/**********************************************************************************
Function	: Bsp_Sys_IrqInit
Description : 中断向量初始化
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_IrqInit(void)
{
	R_Interrupt_Initialize_ForPE();
}

/**********************************************************************************
Function	: Bsp_Sys_WriteProtect
Description : 写保护寄存器操作
Param		: reg - 寄存器地址
               val - 写入值
Return		:
**********************************************************************************/
void Bsp_Sys_WriteProtect(volatile uint32 *KCPROT, volatile uint32 *reg, uint32 val)
{
	*KCPROT = _WRITE_PROTECT_ENABLE;
	*reg = val;
	*KCPROT = _WRITE_PROTECT_DISABLE;
}

/**********************************************************************************
Function	: Bsp_Sys_SoftwareReset
Description : 软件触发复位
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_SoftwareReset(void)
{
	Bsp_Sys_WriteProtect(&SYSCTRLCLKKCPROT1, &SYSCTRLSWSRESA, 0x00000001);
}

/**********************************************************************************
Function	: Bsp_Sys_GetResetSource
Description : 获取复位源
Param		: 无
Return		:
**********************************************************************************/
enBspRstType Bsp_Sys_GetResetSource(void)
{
	uint8_t i;
	
	for (i = 0; i < 32; i++) {
		if (SYSCTRLRESF & (1 << i)) {
			break;
		}
	}
	SYSCTRLRESFC = 0xffffffff; // 清除本次复位状态标志
	
	return (enBspRstType)i;
}

/**********************************************************************************
Function	: Bsp_Sys_JumpToApplication
Description : 程序地址指定跳转
Param		: 无
Return		:
**********************************************************************************/
void Bsp_Sys_JumpToApplication(uint32_t app_addr)
{
	/* Jump to user application */
	((void (*)(void)) app_addr)();
}
