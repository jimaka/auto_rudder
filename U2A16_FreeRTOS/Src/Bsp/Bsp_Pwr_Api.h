/***********************************************************************************************
    \file    Bsp_Pwr_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_PWR_API_H_
#define _BSP_PWR_API_H_

#include "Bsp_Pwr.h"

extern volatile enPwrStatusType g_Pwr_Status;

void Bsp_Pwr_Init(void);
void Bsp_Pwr_ClearIOHOLD(void);
void Bsp_Pwr_PowerLow(uint16_t sleep_time_s);
void Bsp_Pwr_PowerOff(uint16_t sleep_time_s);

#endif /* END */
