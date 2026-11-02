/***********************************************************************************************
    \file    Bsp_Spi_Api.c
    \brief

    \version
***********************************************************************************************/
#include "Bsp_Spi_Cfg.h"

/*!
    \brief      Bsp_Spi_SendAndRead
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Spi_SendAndRead(enBspSpiChType dev, uint8_t *buff, uint16_t len)
{
	uint16_t i;
	uint8_t data;
	for (i = 0; i < len; i++) {
		while (R_CSI_OperatedStatus(g_Spi_Device[dev].Spi_Dev) == 1); /* Wait idle */
		data = buff[i];
		R_CSI_TransmitBuffer(g_Spi_Device[dev].Spi_Dev, &data, 1); /* Set Transmit Data */
		R_CSI_ReceiveData(g_Spi_Device[dev].Spi_Dev, &data, 1); /* receive data */
		buff[i] = data;
	}
}

/*!
    \brief      Bsp_Spi_GetRxLen
    \param[in]  none
    \param[out] none
    \retval     none
*/
uint16_t Bsp_Spi_GetRxLen(enBspSpiChType dev)
{
	return g_Spi_Device[dev].Rx_Fifo->DataLen;
}

/*!
    \brief      Bsp_Spi_GetTxLen
    \param[in]  none
    \param[out] none
    \retval     none
*/
uint16_t Bsp_Spi_GetTxLen(enBspSpiChType dev)
{
	return g_Spi_Device[dev].Tx_Fifo->DataLen;
}

/*!
    \brief      Bsp_Spi_Rx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Spi_Rx(enBspSpiChType dev, uint8_t *data, uint16_t len)
{
	bool ret = false;
	
	// SPI的发送和接收中断同时处理
#if (SPI_USE_DMA == 0)
//	R_CSI_SetIrq(g_Spi_Device[dev].Spi_Dev, false);
//	R_CSI_SetRxIrq(g_Spi_Device[dev].Spi_Dev, false);
#elif (SPI_USE_DMA == 1)
	R_DMA_SetInterrupt(g_Spi_Dma[dev].TxDma_Dev, false);
	R_DMA_SetInterrupt(g_Spi_Dma[dev].RxDma_Dev, false);
#endif
	
	if (Fifo_PopBuff(g_Spi_Device[dev].Rx_Fifo, data, len)) {
		ret = true;
	}
	
	// SPI的发送和接收中断同时处理
#if (SPI_USE_DMA == 0)
//	R_CSI_SetIrq(g_Spi_Device[dev].Spi_Dev, true);
//	R_CSI_SetRxIrq(g_Spi_Device[dev].Spi_Dev, true);
#elif (SPI_USE_DMA == 1)
	R_DMA_SetInterrupt(g_Spi_Dma[dev].TxDma_Dev, true);
	R_DMA_SetInterrupt(g_Spi_Dma[dev].RxDma_Dev, true);
#endif
	
	return ret;
}

/*!
    \brief      Bsp_Spi_Tx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Spi_Tx(enBspSpiChType dev, uint8_t *data, uint16_t len)
{
	bool ret = false;
	
	// SPI的发送和接收中断同时处理
#if (SPI_USE_DMA == 0)
//	R_CSI_SetIrq(g_Spi_Device[dev].Spi_Dev, false);
//	R_CSI_SetRxIrq(g_Spi_Device[dev].Spi_Dev, false);
#elif (SPI_USE_DMA == 1)
	R_DMA_SetInterrupt(g_Spi_Dma[dev].TxDma_Dev, false);
	R_DMA_SetInterrupt(g_Spi_Dma[dev].RxDma_Dev, false);
#endif
	
#if (SPI_USE_DMA == 0)
	if (Fifo_BlockPushBuff(g_Spi_Device[dev].Tx_Fifo, data, len)) {
		if (Bsp_Gpio_ReadOutPut(g_Spi_Device[dev].Spi_Io)) { // 通过引脚判断是否已经处于发送
			Bsp_Spi_TxIRQ(dev);
		}
		ret = true;
	}
#elif (SPI_USE_DMA == 1)
	if (Fifo_BlockPushBuff(g_Spi_Device[dev].Tx_Fifo, data, len)) {
		if (Bsp_Gpio_ReadOutPut(g_Spi_Device[dev].Spi_Io)) { // 通过引脚判断是否已经处于发送
			if (R_CSI_GetMode(g_Spi_Device[dev].Spi_Dev)) { // 判断是否为SPI从
				if (R_DMA_GetCurLen(g_Spi_Dma[dev].TxDma_Dev) == DMA_BUFF_MAX_SIZE - 1) {
					Bsp_Spi_TxIRQ(dev);
				}
			} else {
				if (R_DMA_GetCurLen(g_Spi_Dma[dev].TxDma_Dev) == 0) {
					Bsp_Spi_TxIRQ(dev);
				}
			}
		}
		ret = true;
	}
#endif
	
	// SPI的发送和接收中断同时处理
#if (SPI_USE_DMA == 0)
//	R_CSI_SetIrq(g_Spi_Device[dev].Spi_Dev, true);
//	R_CSI_SetRxIrq(g_Spi_Device[dev].Spi_Dev, true);
#elif (SPI_USE_DMA == 1)
	R_DMA_SetInterrupt(g_Spi_Dma[dev].TxDma_Dev, true);
	R_DMA_SetInterrupt(g_Spi_Dma[dev].RxDma_Dev, true);
#endif
	
	return ret;
}

/*!
    \brief      Bsp_Spi_RxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Spi_RxIRQ(enBspSpiChType dev)
{
#if (SPI_USE_DMA == 0)
	uint8_t data;
	
	R_CSI_ReceiveData(g_Spi_Device[dev].Spi_Dev, &data, 1); /* receive data */
	Fifo_BlockPushBuff(g_Spi_Device[dev].Rx_Fifo, (uint8_t *)&data, 1);
	
#elif (SPI_USE_DMA == 1)
	uint16_t data_size;
	if (g_Spi_Dma[dev].Rx_DmaBuff[0] == SPI_DATA_HEAD_SOCTOMCU || g_Spi_Dma[dev].Rx_DmaBuff[1] == SPI_DATA_HEAD_SOCTOMCU) {
		data_size = g_Spi_Dma[dev].Rx_DmaBuff[2] << 8;
		data_size |= g_Spi_Dma[dev].Rx_DmaBuff[3];
		if (data_size >0 && data_size <= SPI_DATA_MAX_SIZE) {
			Fifo_BlockPushBuff(g_Spi_Device[dev].Rx_Fifo, &g_Spi_Dma[dev].Rx_DmaBuff[4], data_size);
		}
	} else {
		R_CSI_Stop(g_Spi_Device[dev].Spi_Dev);
		R_DMA_Stop(g_Spi_Dma[dev].RxDma_Dev);
		R_DMA_Stop(g_Spi_Dma[dev].TxDma_Dev);
		Bsp_Spi_Init();
	}
#endif
}

/*!
    \brief      Bsp_Spi_TxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Spi_TxIRQ(enBspSpiChType dev)
{
#if (SPI_USE_DMA == 0)
	uint8_t data = 0x00;
	
	if (Fifo_PopBuff(g_Spi_Device[dev].Tx_Fifo, (uint8_t *)&data, 1)) {
		if (g_Spi_Device[dev].Spi_Io != GPIO_NULL) {
			Bsp_Gpio_WriteOutPut(g_Spi_Device[dev].Spi_Io, GPIO_LOW);
		}
		R_CSI_TransmitBuffer(g_Spi_Device[dev].Spi_Dev, &data, 1);
		// R_CSI_TrigTxInt(g_Spi_Device[dev].Spi_Dev);
	} else {
		if (g_Spi_Device[dev].Spi_Io != GPIO_NULL) {
			Bsp_Gpio_WriteOutPut(g_Spi_Device[dev].Spi_Io, GPIO_HIG);
		}
		if (R_CSI_GetMode(g_Spi_Device[dev].Spi_Dev)) { // 判断是否为SPI从
			R_CSI_TransmitBuffer(g_Spi_Device[dev].Spi_Dev, &data, 1); // 从机需要填充数据到发送寄存器
		}
	}
#elif (SPI_USE_DMA == 1)
	uint16_t data_size;
	if (g_Spi_Device[dev].Tx_Fifo->DataLen < SPI_DATA_MAX_SIZE) {
		data_size = g_Spi_Device[dev].Tx_Fifo->DataLen;
	} else {
		data_size = SPI_DATA_MAX_SIZE;
	}
	g_Spi_Dma[dev].Tx_DmaBuff[0] = SPI_DATA_HEAD_MCUTOSOC;
	g_Spi_Dma[dev].Tx_DmaBuff[1] = SPI_DATA_HEAD_MCUTOSOC;
	g_Spi_Dma[dev].Tx_DmaBuff[2] = data_size >> 8;
	g_Spi_Dma[dev].Tx_DmaBuff[3] = data_size;
	if (Fifo_PopBuff(g_Spi_Device[dev].Tx_Fifo, &g_Spi_Dma[dev].Tx_DmaBuff[4], data_size)) {
		// 到这里说明新数据已经放到DMA准备好发送
		if (g_Spi_Device[dev].Spi_Io != GPIO_NULL) {
			Bsp_Gpio_WriteOutPut(g_Spi_Device[dev].Spi_Io, GPIO_LOW);
		}
		if (!R_CSI_GetMode(g_Spi_Device[dev].Spi_Dev)) { // SPI主发送数据
			R_DMA_SoftReload(g_Spi_Dma[dev].TxDma_Dev, DMA_BUFF_MAX_SIZE);
			R_DMA_SoftwareTrigger(g_Spi_Dma[dev].TxDma_Dev); // 触发本次DMA传输
		}
	} else {
		if (g_Spi_Device[dev].Spi_Io != GPIO_NULL) { // 每次通信结束都确保引脚释放
			Bsp_Gpio_WriteOutPut(g_Spi_Device[dev].Spi_Io, GPIO_HIG);
		}
	}
//	memset(&g_Spi_Dma[dev].Tx_DmaBuff[4 + data_size], SPI_DATA_HEAD_MCUTOSOC, SPI_DATA_MAX_SIZE - data_size); // 对多余的数据进行填充
#endif
}

/*!
    \brief      Bsp_Spi_ErIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Spi_ErIRQ(enBspSpiChType dev)
{
#if (SPI_USE_DMA == 0)
	
#elif (SPI_USE_DMA == 1)
	R_CSI_Stop(g_Spi_Device[dev].Spi_Dev);
	R_DMA_Stop(g_Spi_Dma[dev].RxDma_Dev);
	R_DMA_Stop(g_Spi_Dma[dev].TxDma_Dev);
	Bsp_Spi_Init();
#endif
}

/*!
    \brief      Bsp_Spi_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Spi_Init(void)
{
	uint8_t dev;
	
	for (dev = 0; dev < SPI_CH_MAX; dev++) {
		R_CSI_Init(g_Spi_Device[dev].Spi_Dev);
		R_CSI_Start(g_Spi_Device[dev].Spi_Dev);
		R_CSI_SetIrq(g_Spi_Device[dev].Spi_Dev, true);
		
#if (SPI_USE_DMA == 0)
		R_CSI_TrigTxInt(g_Spi_Device[dev].Spi_Dev);
//		R_CSI_SetTxIrq(g_Spi_Device[dev].Spi_Dev, true);
//		R_CSI_SetRxIrq(g_Spi_Device[dev].Spi_Dev, true);
#elif (SPI_USE_DMA == 1)
		R_DMA_Init(g_Spi_Dma[dev].RxDma_Dev);
		R_DMA_Start(g_Spi_Dma[dev].RxDma_Dev);
		
		R_DMA_Init(g_Spi_Dma[dev].TxDma_Dev);
		R_DMA_Start(g_Spi_Dma[dev].TxDma_Dev);
		if (R_CSI_GetMode(g_Spi_Device[dev].Spi_Dev)) { // 判断是否为SPI从
			R_DMA_SoftwareTrigger(g_Spi_Dma[dev].TxDma_Dev); // 触发本次DMA传输
		}
#endif
	}
}
