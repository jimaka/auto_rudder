/***********************************************************************************************
    \file    Delay.c
    \brief

    \version
***********************************************************************************************/
#include "Delay.h"

/*************************************************汇编循环延时*************************************************/
// 执行一次循环，延时CYCLE_ASM_NUM个主频周期，根据具体cpu决定
#if defined(ARM)
	#define CYCLE_ASM_NUM		(6u)
#elif defined(RH850)
	#define CYCLE_ASM_NUM		(4u)
#endif

#define ewarm
#if defined(ewarm) || defined(DOXYGEN)
void SysCtlDelay(uint32_t ulCount)
{
	__asm volatile(
#if defined(ARM)
		"    subs		r0, #1\n"
		"    bne.n		SysCtlDelay\n"
#elif defined(RH850)
		"    add		-1, r6\n"
		"    bnz		_SysCtlDelay \n"
#endif
	);
}
#endif
#if defined(codered) || defined(gcc) || defined(sourcerygxx)
void __attribute__((naked)) SysCtlDelay(uint32_t ulCount)
{
	__asm volatile(
#if defined(ARM)
		"    subs		r0, #1\n"
		"    bne		SysCtlDelay\n");
#elif defined(RH850)
		"    add		-1, r6\n"
		"    bnz		_SysCtlDelay \n");
#endif
	);
}
#endif
#if defined(rvmdk) || defined(__ARMCC_VERSION)
__asm void SysCtlDelay(uint32_t ulCount)
{
#if defined(ARM)
	subs		r0, #1;
	bne			SysCtlDelay;
	bx			lr;
#elif defined(RH850)
	add			- 1, r6;
	bnz			_SysCtlDelay;
#endif
}
#endif

/*!
    \brief      使用汇编循环进行ms级等待延时
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Delay_Asm_Ms(uint32_t cup_clk, uint32_t time)
{
	time *= (cup_clk / (1000 * CYCLE_ASM_NUM));
	SysCtlDelay(time);
}

/*!
    \brief      使用汇编循环进行us级等待延时
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Delay_Asm_Us(uint32_t cup_clk, uint32_t time)
{
	time *= (cup_clk / (1000 * 1000 * CYCLE_ASM_NUM));
	SysCtlDelay(time);
}

/*************************************************使用定时器延时*************************************************/
volatile static uint32_t gTick;

/*!
    \brief      Delay_TickAdd
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Delay_TickAdd(void)
{
	gTick++;
}

/**
  * @brief Provides a tick value in millisecond.
  * @note This function is declared as __weak to be overwritten in case of other
  *       implementations in user file.
  * @retval tick value
  */
uint32_t Delay_GetTick(void)
{
	return gTick;
}

/**
  * @brief Provides a tick value in millisecond.
  * @note This function is declared as __weak to be overwritten in case of other
  *       implementations in user file.
  * @retval tick value
  */
void Delay_SetTick(uint32_t tick)
{
	gTick = tick;
}

/*!
    \brief      使用定时器进行等待延时
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Delay_Timer(uint32_t Delay)
{
	uint32_t tickstart = Delay_GetTick();
	
	while ((Delay_GetTick() - tickstart) < Delay);
}

/*!
    \brief      使用定时器进行计时
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Delay_Until(uint32_t *runtimer, uint32_t Delay)
{
	uint32_t current_tick = Delay_GetTick();
	
	if (Delay == 0 || (current_tick - *runtimer) < Delay) {
		return false;
	} else {
		*runtimer = current_tick;
		return true;
	}
}

/*!
    \brief      条件时间延时判断
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Delay_ConditionJudge(bool condition, uint32_t *runtimer, uint32_t delay)
{
	if (condition) { // 条件
		if (Delay_Until(runtimer, delay)) { // 条件满足，进行时间延时条件判断
			return true;
		}
	} else {
		*runtimer = Delay_GetTick(); // 条件不满足，直接清除延时计时器时间
	}
	
	return false;
}
