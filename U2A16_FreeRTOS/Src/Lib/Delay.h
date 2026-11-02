/***********************************************************************************************
    \file    Delay.h
    \brief

    \version
***********************************************************************************************/
#ifndef _DELAY_H_
#define _DELAY_H_

#include "CommLib.h"

void SysCtlDelay(uint32_t ulCount);
void Delay_Asm_Ms(uint32_t cup_clk, uint32_t time);
void Delay_Asm_Us(uint32_t cup_clk, uint32_t time);

void Delay_TickAdd(void);
uint32_t Delay_GetTick(void);
void Delay_SetTick(uint32_t tick);
void Delay_Timer(uint32_t Delay);
bool Delay_Until(uint32_t *runtimer, uint32_t Delay);
bool Delay_ConditionJudge(bool condition, uint32_t *runtimer, uint32_t delay);

#endif /* END */
