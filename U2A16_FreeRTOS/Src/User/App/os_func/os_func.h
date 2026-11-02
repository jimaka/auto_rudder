/***********************************************************************************************
    \file		os_func.h
    \brief
    \version
***********************************************************************************************/
#ifndef _OS_FUNC_H_
#define _OS_FUNC_H_

#include "Delay.h"

// FreeRTOS API
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

//extern SemaphoreHandle_t g_CanA_Rx_Semaphore;
//extern SemaphoreHandle_t g_CanB_Rx_Semaphore;
//extern SemaphoreHandle_t g_Spi1_TxRx_Semaphore;
//extern SemaphoreHandle_t g_Spi2_TxRx_Semaphore;
//extern SemaphoreHandle_t g_SpiTxTimeOutSemaphore[SPI_CH_MAX];
//extern SemaphoreHandle_t g_SpiProtocol_Semaphore[SPI_CH_MAX];

void Os_Semaphore_Init(void);
void Os_Task_Init(void);

#endif /* END */
