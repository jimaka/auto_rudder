/***********************************************************************************************
    \file    Bsp_Gpio_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_GPIO_API_H_
#define _BSP_GPIO_API_H_

#include "Bsp_Gpio.h"

// 定义Gpio引脚高低定义
typedef enum {
	GPIO_LOW,
	GPIO_HIG,
} enBspIoLevelType;

#define GPIO_NULL           GPIO_MAX

void Bsp_Gpio_WriteOutPut(enBspGpioType pin, enBspIoLevelType out_put);
enBspIoLevelType Bsp_Gpio_ReadOutPut(enBspGpioType pin);
enBspIoLevelType Bsp_Gpio_ReadInPut(enBspGpioType pin);

void Bsp_Gpio_Init(void);
void Bsp_Gpio_PinInit(enBspGpioType pin);
void Bsp_Gpio_Exti_Init(void);
void Bsp_Gpio_Exti_Sw(enBspExitType pin, bool sw);

//void Bsp_Gpio_UartRxExti_Sw(bool sw);

#endif /* END */
