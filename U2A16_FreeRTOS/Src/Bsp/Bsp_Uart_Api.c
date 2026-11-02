/***********************************************************************************************
    \file    Bsp_Uart_Api.c
    \brief

    \version
***********************************************************************************************/
#include "Bsp_Uart_Cfg.h"

/*!
    \brief      Bsp_Uart_Rx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Uart_Rx(enBspUartChType dev, uint8_t *data, uint16_t len)
{
	bool ret = false;
	
	R_LIN_SetRxInterrupt(Uart_Device[dev], false);
	if (Fifo_PopBuff(&g_Uart_Rx_Fifo[dev], data, len)) {
		ret = true;
	}
	R_LIN_SetRxInterrupt(Uart_Device[dev], true);
	
	return ret;
}

/*!
    \brief      Bsp_Uart_Tx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Uart_Tx(enBspUartChType dev, uint8_t *data, uint16_t len)
{
	bool ret = false;
	
	R_LIN_SetTxInterrupt(Uart_Device[dev], false);
	if (Fifo_BlockPushBuff(&g_Uart_Tx_Fifo[dev], data, len)) {
		if (R_LIN_OperatedStatus(Uart_Device[dev]) == 0) { // 判断是否空闲
			Bsp_Uart_TxIRQ(dev); // 主机需要触发TX中断
		}
		ret = true;
	}
	R_LIN_SetTxInterrupt(Uart_Device[dev], true);
	
	return ret;
}

/*!
    \brief      Bsp_Uart_TxStateGet
    \param[in]  none
    \param[out] none
    \retval     true=串口正在发送数据中 false=串口数据已经发完
*/
bool Bsp_Uart_TxStateGet(enBspUartChType dev)
{
	return (!R_LIN_OperatedStatus(Uart_Device[dev]));
}

/*!
    \brief      Bsp_Uart_RxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Uart_RxIRQ(enBspUartChType dev)
{
	uint8_t data;
	MD_STATUS res;
	
	res = R_LIN_ReceiveData(Uart_Device[dev], &data); /* receive data */
	if (res == MD_OK) {
		Fifo_BlockPushBuff(&g_Uart_Rx_Fifo[dev], &data, 1);
	}
}

/*!
    \brief      Bsp_Uart_TxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Uart_TxIRQ(enBspUartChType dev)
{
	uint8_t data;
	
	if (Fifo_PopBuff(&g_Uart_Tx_Fifo[dev], &data, 1)) {
		R_LIN_TransmitBuffer(Uart_Device[dev], &data, 1);
	}
}

/*!
    \brief      Bsp_Uart_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Uart_Init(void)
{
	uint8_t dev;
	for (dev = 0; dev < UART_CH_MAX; dev++) {
		R_LIN_Init(Uart_Device[dev]);
		R_LIN_Start(Uart_Device[dev]);
	}
}
