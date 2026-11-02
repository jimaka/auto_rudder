/***********************************************************************************************
    \file    Bsp_Uart_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_UART_API_H_
#define _BSP_UART_API_H_

#include "Bsp_Uart.h"

//extern stFifoType g_Uart_Rx_Fifo[UART_CH_MAX];
//extern stFifoType g_Uart_Tx_Fifo[UART_CH_MAX];

bool Bsp_Uart_Rx(enBspUartChType dev, uint8_t *data, uint16_t len);
bool Bsp_Uart_Tx(enBspUartChType dev, uint8_t *data, uint16_t len);
bool Bsp_Uart_TxStateGet(enBspUartChType dev);
void Bsp_Uart_RxIRQ(enBspUartChType dev);
void Bsp_Uart_TxIRQ(enBspUartChType dev);
void Bsp_Uart_Init(void);

#endif /* END */
