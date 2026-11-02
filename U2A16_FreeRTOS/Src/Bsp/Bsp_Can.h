/***********************************************************************************************
    \file    Bsp_Can.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_CAN_H_
#define _BSP_CAN_H_

#include "CommLib.h"
#include "Fifo.h"

// 定义Can通道
typedef enum {
	CAN_SCC_A,
	CAN_SCC_B,
	CAN_SCC_C,
	CAN_CH_MAX,
} enBspCanChType;

#endif /* END */
