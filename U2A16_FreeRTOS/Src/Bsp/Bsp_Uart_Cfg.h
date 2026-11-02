/***********************************************************************************************
    \file    Bsp_Uart_Cfg.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_TIMER_CFG_H_
#define _BSP_TIMER_CFG_H_

#include "r_rlin.h"
#include "Bsp_Timer.h"
//#include "Bsp_Gpio.h"

#include "Bsp_Uart_Api.h"

/***********************************************************************************************/
//#define GPIO_UART1_RX_PORT			 Port10
//#define GPIO_UART1_RX_PIN			 9
//#define GPIO_UART1_TX_PORT			 Port10
//#define GPIO_UART1_TX_PIN	         10

// 收发缓存定义
#define UART_DEFAULT_SIZE	(530)	/*!< 默认的FIFO缓存大小 */
// Uart1
static uint8_t gUart1RxBuffer[UART_DEFAULT_SIZE] = {0};
static uint8_t gUart1TxBuffer[UART_DEFAULT_SIZE] = {0};

static stFifoType g_Uart_Rx_Fifo[UART_CH_MAX] = {
	{
		0, // Head
		0, // Tail;
		sizeof(gUart1RxBuffer), // BuffLen
		0, // DataLen
		gUart1RxBuffer, // *Buffer
	},
};
static stFifoType g_Uart_Tx_Fifo[UART_CH_MAX] = {
	{
		0, // Head
		0, // Tail;
		sizeof(gUart1TxBuffer), // BuffLen
		0, // DataLen
		gUart1TxBuffer, // *Buffer
	},
};

/*Uart的底层接口定义*/
static const enRLinType Uart_Device[UART_CH_MAX] = {
	RS_RLIN30,
};


#endif /* END */
