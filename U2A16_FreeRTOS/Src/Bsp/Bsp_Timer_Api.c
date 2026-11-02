/***********************************************************************************************
    \file    Bsp_Timer_Api.c
    \brief   the systick configuration file

    \version
***********************************************************************************************/
#include "Bsp_Timer_Cfg.h"

/*!
    \brief      Bsp_Timer_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Timer_Init(void)
{
	R_OSTM_Init(RS_OSTM0);
}

/*!
    \brief      Bsp_Timer_Start
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Timer_Start(void)
{
	R_OSTM_Start(RS_OSTM0); // 开启定时器
}

/*!
    \brief      Bsp_Timer_Stop
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Timer_Stop(void)
{
	R_OSTM_Stop(RS_OSTM0); // 关闭定时器
}
