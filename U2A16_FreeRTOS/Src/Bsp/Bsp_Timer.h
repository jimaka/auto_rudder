/***********************************************************************************************
    \file    Bsp_Timer.h
    \brief   the header file of systick

    \version
***********************************************************************************************/
#ifndef _BSP_TIMER_H_
#define _BSP_TIMER_H_

#include "CommLib.h"
#include "Delay.h"

#define Bsp_SystemCoreClock		240000000 // 系统频率

#define Bsp_Timer_1Ms			Bsp_SystemCoreClock / 1000U // 定时器间隔时间 1ms
#define Bsp_Timer_100Ms			Bsp_SystemCoreClock / 100U // 定时器间隔时间 100ms

#define Bsp_Delay_Us(t)			Delay_Asm_Us(Bsp_SystemCoreClock, t)
#define Bsp_Delay_Ms(t)			Delay_Asm_Ms(Bsp_SystemCoreClock, t)

#endif /* END */
