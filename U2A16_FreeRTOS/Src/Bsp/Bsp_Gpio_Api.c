/***********************************************************************************************
    \file    Bsp_Gpio_Api.c
    \brief

    \version
***********************************************************************************************/
#include "Bsp_Gpio_Cfg.h"

/*!
    \brief      Bsp_Gpio_WriteOutPut
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Gpio_WriteOutPut(enBspGpioType pin, enBspIoLevelType out_put)
{
	R_PORT_WriteOutput(g_GpioList[pin].Port, g_GpioList[pin].Pin, (enIolevel)out_put);
}

/*!
    \brief      Bsp_Gpio_ReadOutPut
    \param[in]  none
    \param[out] none
    \retval     none
*/
enBspIoLevelType Bsp_Gpio_ReadOutPut(enBspGpioType pin)
{
	return (enBspIoLevelType)R_PORT_ReadOutput(g_GpioList[pin].Port, g_GpioList[pin].Pin);
}

/*!
    \brief      Bsp_Gpio_ReadInPut
    \param[in]  none
    \param[out] none
    \retval     none
*/
enBspIoLevelType Bsp_Gpio_ReadInPut(enBspGpioType pin)
{
	return (enBspIoLevelType)R_PORT_ReadInput(g_GpioList[pin].Port, g_GpioList[pin].Pin);
}

/*!
    \brief      Bsp_Gpio_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Gpio_Init(void)
{
	uint16_t i;
	
	/*********************打开gpio时钟*********************/
	
	/*********************配置引脚功能映射*********************/
	//GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); // 调试口使能SW关闭JTAG
	
	/*********************配置各个gpio引脚*********************/
	for (i = 0; i < GPIO_MAX; i++) {
		R_PORT_GpioInit(g_GpioList[i].Port, g_GpioList[i].Pin, (stIoModeType *)&g_GpioList[i].Mode);
	}
	
	/*********************配置外部中断引脚*********************/
//	Bsp_Gpio_Exti_Init();
}

/*!
    \brief      Bsp_Gpio_PinInit
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Gpio_PinInit(enBspGpioType pin)
{
	R_PORT_GpioInit(g_GpioList[pin].Port, g_GpioList[pin].Pin, (stIoModeType *)&g_GpioList[pin].Mode);
}

/***********************************************中断引脚功能配置***************************************************/

/*!
    \brief      Bsp_Gpio_Exti_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Gpio_Exti_Init(void)
{
	R_Intc_Init();
}

/*!
    \brief      Bsp_Gpio_Exti_Sw
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Gpio_Exti_Sw(enBspExitType pin, bool sw)
{
	R_Intc_Sw(g_ExitList[pin], sw);
}
