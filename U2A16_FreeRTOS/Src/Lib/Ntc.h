/***********************************************************************************************
    \file    Ntc.h
    \brief

    \version
***********************************************************************************************/
#ifndef _NTC_H_
#define _NTC_H_

#include "CommLib.h"

#define NTC_T_NB		(190)
#define NTC_T_OFFSET	(50)
extern const uint32_t NTC103AT[NTC_T_NB];

int16_t Get_Ntc_T(uint32_t ntc_r);

#endif /* END */
