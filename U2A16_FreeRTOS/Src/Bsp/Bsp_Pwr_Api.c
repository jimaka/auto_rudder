/***********************************************************************************************
    \file    Bsp_Pwr_Api.c
    \brief

    \version
***********************************************************************************************/
#include "Bsp_Pwr_Cfg.h"

volatile enPwrStatusType g_Pwr_Status = PWR_STATUS_RUN;

/*!
    \brief      Bsp_Pwr_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Pwr_Init(void)
{
	R_CGC_Create();
}

/*!
    \brief      Bsp_Pwr_ClearIOHOLD
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Pwr_ClearIOHOLD(void)
{
//	protected_write(WPROTRPROTCMD0, WPROTRPROTS0, STBC_IOHOLDIOHOLD, 0x00000000);
}

/*!
    \brief      Bsp_Pwr_PowerLow
    \param[in]  sleep_time_s：本次休眠时间，如果为0则一直保持休眠，但是如果被外部唤醒则不会等待休眠时间，单位s
    \param[out] none
    \retval     none
*/
void Bsp_Pwr_PowerLow(uint16_t sleep_time_s)
{
//	R_Config_STBC_Prepare_Stop_Mode();
//	R_Config_STBC_Start_Stop_Mode();
}

/*!
    \brief      Bsp_Pwr_PowerOff
    \param[in]  sleep_time_s：本次休眠时间，如果为0则一直保持休眠，但是如果被外部唤醒则不会等待休眠时间，单位s
    \param[out] none
    \retval     none
*/
void Bsp_Pwr_PowerOff(uint16_t sleep_time_s)
{
	/* Request to enter STOP mode with regulator in low power mode*/
//	R_Config_STBC_Prepare_Deep_Stop_Mode();
//	R_Config_STBC_Start_Deep_Stop_Mode();
	while (1); // Deep_Stop_Mode wakeup will reset
}
