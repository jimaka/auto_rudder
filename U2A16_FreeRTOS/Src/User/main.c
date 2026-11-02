#include "Bsp.h"

#include "os_func.h"

// 申明icf文件中定义的段
#pragma section = ".reset"

enBspRstType g_RstFlag;

bool g_PE0InitOK = false;

/*****************************************************************************
 * Declaration : None
 * Description : None
 * Parameters  : None
 * Return      : None
 *****************************************************************************/
void user_STBC_Init(void)
{
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_OSTM, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_RSCFD, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_RLIN3, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_TSG3, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_ADCJ_AWO, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_ADCJ_ISO, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_MSPI, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_TAUD, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_GTM, 0x00UL);
//    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_RDC, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_TAPA, 0x00UL);
//    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_DSADC_CADC, 0x00UL);
    Bsp_Sys_WriteProtect(&SYSCTRLMSRKCPROT, &SYSCTRLMSR_ETNB, 0x00UL);
}

int main(void)
{
	Bsp_Sys_IrqGlobleDisable();
	Bsp_Sys_IrqVectorMapping((uint32_t)__section_begin(".reset")); // 重定义中断向量表
	
	user_STBC_Init();
	Bsp_Sys_WriteProtect(&PORT0PKCPROT, &PORT0PWE, 0x00UL); // 解除PROT引脚的寄存器保护
	
	g_RstFlag = Bsp_Sys_GetResetSource();
	
	Bsp_Sys_IrqInit();
	Bsp_Pwr_Init();
	Bsp_Timer_Init();
	
//	Bsp_Timer_Stop();
//	Bsp_Timer_Start();
//	Bsp_Sys_IrqGlobleEnable();
	
	g_PE0InitOK = true;
	
//	Os_Task_Init();
	vTaskStartScheduler();
	while(1);
}

unsigned char __low_level_init (int __peId)
{
    if (__peId == 0) {
        // 核心0的早期初始化
		return 1; // 返回1表示继续执行标准的数据段初始化
	} else {
		while(1);
	}
	return 0;
}
