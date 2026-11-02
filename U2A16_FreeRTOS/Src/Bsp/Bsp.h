/***********************************************************************************************
    \file    Bsp.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_H_
#define _BSP_H_

//#include "Bsp_Adc.h"
#include "Bsp_Pwr_Api.h"
#include "Bsp_Timer_Api.h"
#include "Bsp_Uart_Api.h"
#include "Bsp_Spi_Api.h"
#include "Bsp_Can_Api.h"
#include "Bsp_Sys_Api.h"
//#include "Bsp_Rom.h"
#include "Bsp_Gpio_Api.h"
//#include "Bsp_Rtc.h"
//#include "Bsp_Wdg.h"
//#include "Bsp_Pwm.h"
//#include "Bsp_Io_I2c.h"

//#include "Ext.h"

extern enBspRstType g_RstFlag;

void Bsp_Init1(void);
void Bsp_Init2(void);

#endif /* END */
