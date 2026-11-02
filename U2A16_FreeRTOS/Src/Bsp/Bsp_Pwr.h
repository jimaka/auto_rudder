/***********************************************************************************************
    \file    Bsp_Pwr.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_PWR_H_
#define _BSP_PWR_H_

#include "CommLib.h"

// 定义Pwr运行状态
typedef enum {
	PWR_STATUS_RUN,			// 运行状态
	PWR_STATUS_SLEEP,		// 休眠状态
	PWR_STATUS_PRESLEEP,	// 预运行状态，用于从休眠状态临时唤醒做一次系统检查；处理问题之后又会回到休眠
} enPwrStatusType;

#endif /* END */
