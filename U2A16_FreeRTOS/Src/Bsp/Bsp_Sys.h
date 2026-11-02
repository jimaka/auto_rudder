/***********************************************************************************************
    \file    Bsp_Sys.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_SYS_H_
#define _BSP_SYS_H_

#include "CommLib.h"
#include "Delay.h"
#include "r_device.h"

// 提供给APP层应用的中断API接口定义
typedef void (*Bsp_Sys_IrqApiFuncType)(void);

// 提供给APP层应用的中断API接口
//extern Bsp_Sys_IrqApiFuncType Bsp_Sys_IrqApiTimer1;

#endif /* _BSP_SYS_H_ */
